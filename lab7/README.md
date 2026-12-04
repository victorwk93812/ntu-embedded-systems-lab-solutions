# Lab 7 — MP34DT01 microphone sampling rate on a logic analyzer

A Rust/embassy-stm32 port of the Mbed OS demo in `b-l475e-iot01a-audio-mbed/`. It
differs from the demo in two ways:

- It runs continuously from boot, with no button, no two-second recording, no WAV
  file and no serial dump. The audio is discarded.
- Each time the top half of `PCM_Buffer` is filled, one pin toggles. Each time the
  bottom half is filled, the other pin toggles. The audio sampling frequency can then
  be measured with a logic analyzer.

```
firmware/src/main.rs    clocks, DMA ring buffer, the event loop
firmware/src/dfsdm.rs   small register driver for DFSDM1 (embassy has none)
```

## Wiring

| Signal | MCU pin | Board header |
|---|---|---|
| Pin 1, top half | PD14 | Arduino D2 |
| Pin 2, bottom half | PB0 | Arduino D3 |
| Ground | GND | Arduino GND |

## What to expect on the analyzer

`PCM_Buffer` holds 32 samples, so each half is 16 samples and each pin toggles once
every 32 samples. A full square-wave cycle is two toggles, or 64 samples:

```
sampling frequency = pin frequency × 64
```

| Measurement | Expected | Why |
|---|---|---|
| Each pin | ≈ 249.95 Hz square wave, about 2 ms high, 2 ms low | 15,997 Hz / 64 |
| Pin 2 relative to pin 1 | ≈ 1 ms offset, a quarter period | 16 samples |
| Computed sampling frequency | ≈ 15,997 Hz | see below |

The demo asks for "16 kHz", but its clock tree gives slightly less:

```
audio clock      48 MHz / 6 × 43 / 7          = 49.142857 MHz
microphone clock 49.142857 MHz / 24           =  2.047619 MHz
sampling rate    2.047619 MHz / 128 (filter)  = 15,997 Hz
```

The 48 MHz source is the MSI oscillator locked to the board's 32.768 kHz crystal. In
that mode it does not land exactly on 48 MHz, so a reading a little away from 15,997 Hz
is normal.

## Run it

```sh
cd firmware
cargo run --release
```

Ctrl-C detaches and the board keeps running. The log prints one line per second:

```
[INFO ] 1000 half-buffer events, about 15994 samples/s, last peak 622
```

- **`last peak`** is the largest sample in the last buffer. It should jump when you
  clap near the board.
- **`samples/s`** reads 15,994, not 15,997, because of how it is measured. Embassy's
  timer divides 80 MHz by 2441 to get its 32,768 Hz tick, which comes out 0.0166% fast.
  The timer also runs from the same oscillator as the audio, so this figure cannot show
  an oscillator error. **The logic analyzer is the real measurement.**

The logging is only a sanity check and is not needed for the pins. To remove it, delete
the `events` block at the end of the loop in `main.rs`.

## How it works

```
MP34DT01 --PDM--> DFSDM1 channel 2 --> filter 0 (Sinc3, ÷128) --> DMA1 channel 4
                                                                       |
                                       32-word circular buffer <-------+
                                                |
       half-transfer / transfer-complete interrupt wakes the task
                                                |
                     convert the half into PCM_Buffer, toggle its pin
```

The DMA fills a buffer of raw 32-bit filter results. When a half is ready, the task
converts it to 16-bit samples in the matching half of `pcm`, as the Mbed BSP's callbacks
do (`raw / 256`, saturated), and then toggles that half's pin.

The DMA's remaining-transfer counter (CNDTR) tells which half just completed. It counts
down from 32. If it is 16 or less, the DMA is now writing the bottom half, so the top
half is the one that finished.

### Mapping from the Mbed demo

| Mbed demo | This port |
|---|---|
| `SetSysClock`, `MX_DFSDM1_ClockConfig` | `clocks()` in `main.rs` |
| `DFSDM_ChannelMspInit`, `MX_DFSDM1_Init`, `HAL_DFSDM_*Init` | `Microphone::new` in `dfsdm.rs` |
| `HAL_DFSDM_FilterRegularStart_DMA` | `ReadableRingBuffer::new`, `ring.start()`, `mic.start()` |
| `Audio_DigMic1RecBuff` | `dma_buf` |
| `PCM_Buffer` | `pcm` |
| `HAL_DFSDM_FilterRegConvHalfCpltCallback` + `BSP_AUDIO_IN_HalfTransfer_CallBack` | the top-half branch of the loop |
| `HAL_DFSDM_FilterRegConvCpltCallback` + `BSP_AUDIO_IN_TransferComplete_CallBack` | the bottom-half branch of the loop |
| Button, `TARGET_AUDIO_BUFFER`, WAV dump | removed |

### Three things worth knowing

**embassy-stm32 has no DFSDM driver.** `stm32-metapac` has no DFSDM registers for this
chip either, so `dfsdm.rs` writes them directly. Values come from the demo's BSP and bit
positions from ST's `stm32l475xx.h`.

**Flash wait states must be raised before `embassy_stm32::init`.** Embassy 0.6 switches
the running MSI to 48 MHz before it programs the flash wait states. At the reset value
of 0 wait states the core reads garbage from flash and locks up before printing
anything. `main` sets the maximum first, and `init` then lowers it to the right value.
Labs 2 and 4 never hit this because they run from HSI.

**A debugger attach can lose samples.** Starting a debugger session can stop the CPU for
longer than 2 ms, while the DMA keeps running and laps the reader. The firmware recovers
by itself, sometimes with a `DMA overrun` warning, and works out which half is ready from
CNDTR each time rather than assuming the halves alternate. So a debugger attach cannot
leave the pins stuck or swap their meaning.

The pins toggle in the woken task, not inside the interrupt handler, so each toggle lags
its interrupt slightly. The lag is nearly constant, so it does not change the measured
frequency.

## Results (2026-11-05)

Measured on the board, without a logic analyzer:

| Check | Result |
|---|---|
| Half-buffer events, 70 s after a reset | 68 of 69 one-second windows had exactly 1000; the other (970) was the debugger attaching; no overruns logged |
| `DFSDM_FLT0ISR` regular overrun flag | clear |
| Clock and DFSDM registers read back over SWD | match the values above; MSI PLL mode on |
| DMA buffer contents | smooth waveform around a DC offset, so real audio |
| Pin output registers (PD14, PB0) | changing while running |

**Logic analyzer:** the pin signals were later measured with a logic analyzer and the
measurement worked. The readings are not recorded here, so the table in
[What to expect on the analyzer](#what-to-expect-on-the-analyzer) still holds the
calculated values.
