# Lab 2 Report — IMU streaming over Wi-Fi, in Rust

## 1. What was built

| Part | Implementation |
|---|---|
| Sensor | LSM6DSL on I2C2, 104 Hz internal rate, sampled at 50 Hz, ±2 g, ±2000 dps |
| Transport | Board is a TCP server on port 5000 via the ISM43362 Wi-Fi module on SPI3 |
| Data format | Newline-delimited JSON, one sample per line |
| Host GUI | Rust + egui: accelerometer and gyroscope plots over a 10 s window, live values, tilt, temperature |
| Optional part | LSM6DSL significant-motion detector → INT1 → PD11 → EXTI15_10 → event counter → red banner and event log on the PC |

## 2. Architecture

```
 LSM6DSL ──I2C2──►┌──────────────── STM32L475 (embassy, one executor) ─────────────────┐
   INT1 ──PD11───►│ sensor_task                          net_task                     │
   (EXTI11)       │  every 20 ms: read 14 B burst  ──►  SAMPLES   ──► batch → JSON ──►│──SPI3──► ISM43362 ──Wi-Fi──► PC
                  │  INT1 edge: FUNC_SRC1, sm += 1      Channel<32>    S3 send        │ (PE0 CS, PE1 DRDY/EXTI1)
                  │  LD1 flash                                         LD2 status     │
                  └────────────────────────────────────────────────────────────────────┘
 PC: net thread (std::net, reconnects) ──mpsc──► egui thread (plots, banner, log)
```

Each task owns its peripherals outright. The sensor task owns the I2C bus, the
INT1 line and LD1. The network task owns SPI3, the Wi-Fi control pins and LD2.
The only shared object is the bounded `Channel`, so no mutex is needed. When no
client is connected, `try_send` drops samples. The significant-motion count
travels inside every sample, so an event is never lost with a dropped sample.

Interrupts are handled by embassy's EXTI handler, bound with
`bind_interrupts!`. The handler only wakes the task awaiting the edge:
`wait_for_rising_edge` on PD11 for motion, and `wait_for_high` on PE1 for Wi-Fi
data-ready. The sensor task keeps one edge future alive across many sampling
ticks, so EXTI11 stays armed between samples and a short INT1 pulse cannot fall
into a gap.

## 3. Pin map

Source: UM2153 Table 11, cross-checked with ST's `es_wifi_io.c` and Zephyr's
`disco_l475_iot1.dts`.

| Function | Pins |
|---|---|
| LSM6DSL | I2C2, SCL PB10 and SDA PB11 (AF4), 7-bit address 0x6A |
| LSM6DSL INT1 | PD11, EXTI line 11, shared vector EXTI15_10 |
| ISM43362 SPI | SPI3, SCK PC10, MISO PC11, MOSI PC12 (AF6) |
| ISM43362 control | CS PE0, CMD/DATA READY PE1 (EXTI1), RST PE8, BOOT0 PB12, WAKEUP PB13 |
| Other SPI3 devices | BLE module CS PD13 and sub-GHz radio CS PB5, held high |
| LEDs | LD1 PA5 (motion), LD2 PB14 (connection) |

## 4. Protocol

**Board → PC:** one JSON object per line.

```json
{"seq":812,"t":16240,"a":[-12,8,1003],"g":[140,-70,0],"temp":2731,"sm":2}
```

| Field | Meaning | Unit |
|---|---|---|
| `seq` | Sample counter; gaps mean the board dropped samples | — |
| `t` | Board time since boot | ms |
| `a` | Acceleration x, y, z | mg |
| `g` | Angular rate x, y, z | mdps |
| `temp` | Die temperature | 1/100 °C |
| `sm` | Significant-motion events since boot | count |

Integers keep the firmware free of float formatting and make the values exact.
Several samples are packed into one Wi-Fi `S3` send of at most 1200 bytes.

**Wi-Fi module commands,** matching ST's `es_wifi.c`:

| Step | Commands |
|---|---|
| Identify | `I?` |
| Join | `C1=ssid`, `C2=password`, `C3=security`, `C0` |
| Own IP | `C?`, comma field 5 |
| Start server | `P0=0`, `PK=1,3000`, `P1=0`, `P8=1`, `P2=port`, `P5=11`, `S2=1000` |
| Is a client connected? | `MR` to flush async messages, then `P?`; `0,0.0.0.0,…` means none |
| Send | `S3=NNNN\r` followed by the payload in the same chip-select window |
| Drop client | `P0=0`, `P5=10` |

## 5. CMSIS C vs Cube HAL C vs Rust (embassy)

Three operations this lab needs, written at each layer. "CMSIS" here means the
register-level style using the CMSIS device header (`stm32l475xx.h`: `GPIOD->MODER`,
`EXTI->IMR1`, …) and CMSIS-Core functions (`NVIC_EnableIRQ`). "Cube HAL" is
STM32Cube's HAL and BSP, which the course's C templates are built on.

### 5.1 PD11 as a rising-edge interrupt (LSM6DSL INT1)

CMSIS:

```c
RCC->AHB2ENR |= RCC_AHB2ENR_GPIODEN;            // clock the GPIO port
RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;           // clock SYSCFG, which owns the EXTI mux
GPIOD->MODER &= ~GPIO_MODER_MODE11;             // PD11 = input
SYSCFG->EXTICR[2] = (SYSCFG->EXTICR[2] & ~SYSCFG_EXTICR3_EXTI11)
                  | SYSCFG_EXTICR3_EXTI11_PD;   // EXTI line 11 listens to port D
EXTI->RTSR1 |= EXTI_RTSR1_RT11;                 // rising edge
EXTI->IMR1  |= EXTI_IMR1_IM11;                  // unmask line 11
NVIC_SetPriority(EXTI15_10_IRQn, 5);
NVIC_EnableIRQ(EXTI15_10_IRQn);

void EXTI15_10_IRQHandler(void) {               // name must match the vector table exactly
    if (EXTI->PR1 & EXTI_PR1_PIF11) {
        EXTI->PR1 = EXTI_PR1_PIF11;             // write 1 to clear, or the IRQ re-fires
        motion_flag = 1;                        // volatile, polled by main or a task
    }
}
```

Cube HAL:

```c
__HAL_RCC_GPIOD_CLK_ENABLE();
GPIO_InitTypeDef gpio = { .Pin = GPIO_PIN_11, .Mode = GPIO_MODE_IT_RISING, .Pull = GPIO_NOPULL };
HAL_GPIO_Init(GPIOD, &gpio);                    // also programs SYSCFG and EXTI
HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

void EXTI15_10_IRQHandler(void) {               // stm32l4xx_it.c: one call per pin on this vector
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_11);
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13);      // the user button shares the vector
}
void HAL_GPIO_EXTI_Callback(uint16_t pin) {     // weak symbol, one callback for all pins
    if (pin == GPIO_PIN_11) osSemaphoreRelease(motionSem);
}
```

Rust (this lab):

```rust
bind_interrupts!(struct Irqs {
    EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
});
let mut int1 = ExtiInput::new(p.PD11, p.EXTI11, Pull::None, Irqs); // clocks, mux, edge, NVIC
int1.wait_for_rising_edge().await;                                   // task sleeps until the edge
```

### 5.2 Reading 14 bytes from the LSM6DSL

CMSIS, on the L4's I2C peripheral, after clock, pin and `TIMINGR` setup and
without the NACK and timeout handling a real driver needs:

```c
I2C2->CR2 = (0x6A << 1) | (1 << I2C_CR2_NBYTES_Pos) | I2C_CR2_START;           // write 1 byte
while (!(I2C2->ISR & I2C_ISR_TXIS)) {}
I2C2->TXDR = 0x20;                                                            // OUT_TEMP_L
while (!(I2C2->ISR & I2C_ISR_TC)) {}
I2C2->CR2 = (0x6A << 1) | I2C_CR2_RD_WRN | (14 << I2C_CR2_NBYTES_Pos)
          | I2C_CR2_AUTOEND | I2C_CR2_START;                                  // repeated start, read 14
for (int i = 0; i < 14; i++) { while (!(I2C2->ISR & I2C_ISR_RXNE)) {} buf[i] = I2C2->RXDR; }
```

Cube HAL and BSP:

```c
if (HAL_I2C_Mem_Read(&hi2c2, 0x6A << 1, 0x20, I2C_MEMADD_SIZE_8BIT, buf, 14, 100) != HAL_OK) {
    /* error: caller must remember to check */
}
// or, with the board BSP: BSP_ACCELERO_AccGetXYZ(int16_t xyz[3]);  (float-scaled, one sensor at a time)
```

Rust (this lab, `lsm6dsl.rs`):

```rust
let mut raw = [0u8; 14];
self.i2c.write_read(ADDRESS, &[reg::OUT_TEMP_L], &mut raw).map_err(|_| Error::Bus)?;
```

`self.i2c` is any `embedded_hal::i2c::I2c`, not an STM32 type. The same driver
compiles unchanged against an ESP32 or nRF HAL. Note the address convention:
the HAL takes the 8-bit form (`0x6A << 1`), embedded-hal takes the 7-bit form (`0x6A`).

### 5.3 A 16-bit SPI transaction with a software chip select (Wi-Fi module)

CMSIS, with SPI3 already configured for master mode, 16-bit frames and
software NSS in `CR1`/`CR2`:

```c
GPIOE->BSRR = GPIO_BSRR_BR0;                    // CS low
for (int i = 0; i < n; i++) {
    while (!(SPI3->SR & SPI_SR_TXE)) {}
    *(volatile uint16_t *)&SPI3->DR = words[i];
    while (!(SPI3->SR & SPI_SR_RXNE)) {}
    (void)SPI3->DR;                             // drain RX or the next frame overruns
}
while (SPI3->SR & SPI_SR_BSY) {}
GPIOE->BSRR = GPIO_BSRR_BS0;                    // CS high
```

Cube HAL (ST's `es_wifi_io.c`):

```c
HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_RESET);
HAL_SPI_Transmit(&hspi, (uint8_t *)pdata, len / 2, timeout);  // count is in 16-bit frames, pointer is bytes
HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_SET);
```

Rust (this lab, `eswifi.rs`):

```rust
self.cs.set_low()?;
self.spi.write(&words)?;   // words: &[u16], so the frame size comes from the type
self.cs.set_high()?;
```

### 5.4 Side by side

| Aspect | CMSIS (registers) | Cube HAL / BSP | Rust HAL (embassy + embedded-hal) |
|---|---|---|---|
| Who may touch a peripheral | Anyone who includes the header | Anyone holding the global handle `hi2c2` | Whoever owns the singleton `p.I2C2`; a second owner does not compile |
| Clock enabling | Manual `RCC->…ENR` bits | Manual `__HAL_RCC_…_CLK_ENABLE()` | Done by the constructor |
| Pin alternate function | Manual `MODER`/`AFR` | `GPIO_InitTypeDef` with an AF number you look up | Type-checked: only pins that can be I2C2 SCL are accepted |
| Errors | Status bits you poll | `HAL_StatusTypeDef` return value that is easy to ignore | `Result`; an unhandled error is a compiler warning, `?` propagates it |
| Interrupt vector | Weak `EXTI15_10_IRQHandler` symbol; a typo silently leaves the default handler | Same, plus `HAL_*_Callback` weak callbacks | `bind_interrupts!` checked at compile time; the driver refuses to build without the binding |
| Waiting for an event | `volatile` flag + busy loop, or an RTOS semaphore | RTOS semaphore released in a callback | `.await` on a future; the task sleeps, no flag |
| Concurrency | Superloop, or FreeRTOS threads with their own stacks | FreeRTOS (CMSIS-RTOS API) | Async tasks on one stack; shared data must be `Sync` or behind a mutex, otherwise it does not compile |
| Frame size / units | Programmer's discipline (`len / 2`) | Same | Encoded in types (`&[u16]`) |
| Driver portability | Chip-specific | BSP tied to this board | `embedded-hal` traits: the LSM6DSL and ISM43362 drivers here contain no STM32 code |
| Reach below the HAL | Always there | Via `hi2c2.Instance->…` | Via the PAC (`embassy_stm32::pac` with the `unstable-pac` feature) |

**Where C still wins.** ST ships ready BSP drivers and CubeMX code generation
for this board, and every ST example assumes them. In Rust, this lab had to
write the ISM43362 and LSM6DSL drivers, about 540 lines with comments, by reading ST's C
sources. The Rust HAL also hides a few registers the C HAL exposes. When that
matters, you drop to the PAC.

**Size.** This firmware, with both drivers, two tasks, logging and JSON
formatting, uses 38 KB of flash and 9 KB of static RAM (`llvm-size`). For a fair
comparison, build the C version and run `arm-none-eabi-size` on it.

## 6. Verification done

- Firmware: builds with and without credentials; `clippy -D warnings` and
  `rustfmt --check` are clean. An out-of-range `LAB2_PORT` is rejected at compile time.
- Host: `clippy -D warnings` is clean, and 4 unit tests pass. One of them
  parses the exact line format `fmt_sample` produces.
- End to end without hardware: `mock_board` + client over TCP gave 851 samples
  in 17 s (50 Hz), a motion event detected on time, and automatic reconnection
  after the server was killed and restarted. The GUI was checked by
  screenshot: plots, readouts, the banner and the event log all render.
- **Not yet run on the board** (it was not connected while this was written).
  The first hardware run is step 1 of the README.

## 7. Known uncertainties

- ST's application note AN5040 could not be retrieved. The significant-motion
  register sequence follows ST's STdC driver functions
  (`lsm6dsl_motion_threshold_set`, `lsm6dsl_motion_sens_set`,
  `lsm6dsl_pin_int1_route_set`). ST's current X-CUBE-MEMS1 has no ready
  "enable significant motion" wrapper. The step threshold
  (`SIGNIFICANT_MOTION_STEPS`) may need tuning on real hardware.
- The Wi-Fi scan (`F0`) reply format differs between module firmware versions.
  It is diagnostic only and logged raw.
- The board detects a vanished client through `P?` (ST's own method), failed
  sends and TCP keep-alive. If a crashed client is not noticed, reset the board.
