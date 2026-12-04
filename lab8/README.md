# Lab 8 — accelerometer → low-pass filter + FFT → Wi-Fi, with spectra in the GUI

Lab 2 extended. The board runs three embassy tasks at three priorities:

1. **Sensor task** (highest priority): samples the LSM6DSL accelerometer every 10 ms
   (100 Hz), triggered by a timer.
2. **Filter task** (middle priority): applies a low-pass filter to each axis. Every
   128 samples it also takes the FFT of the last 256, before and after the filter.
3. **Network task** (lowest priority): sends the samples and spectra over Wi-Fi to the
   PC. The PC's GUI plots each axis and its spectrum, raw against filtered.

```
dsp/        filter and FFT code, shared by the firmware and mock_board (no_std, unit-tested)
firmware/   embassy firmware for the board (thumbv7em-none-eabihf)
host/       egui GUI + mock_board (runs on the PC)
```

## DSP in Rust for this chip

Embassy and the STM32 HALs include no DSP, but `no_std` crates cover it. All of them
run on the board's hardware FPU:

| Need | Crate used | Notes |
|---|---|---|
| FFT | `microfft` 0.6 | Pure Rust; `rfft_256` is a 256-point real FFT. The `size-256` feature keeps only the tables needed. |
| IIR filter | `biquad` 0.6 | Butterworth coefficients from a cutoff frequency and Q, in a Direct Form II transposed filter. |
| (not used) | `cmsis_dsp` | Bindings to Arm's C CMSIS-DSP library. It needs an ARM C toolchain to build. |

`dsp/src/lib.rs` wraps the two crates:

- **`LowPass3`:** one 2nd-order Butterworth low-pass per axis, cutoff **5 Hz** at
  100 Hz sampling. It keeps tilt and slow motion and removes vibration, taps and hand
  tremor.
- **`Spectrum::amplitude`:**
  1. Subtracts the window's mean, removing gravity's DC component.
  2. Applies a Hann window.
  3. Runs `rfft_256`.
  4. Scales to one-sided amplitude, `2|X_k| / Σw`, in mg.

  So a 100 mg sine reads 100 mg. Bins are 100/256 = **0.39 Hz** wide and cover 0–50 Hz.

## How the priorities work

Tasks on one embassy executor take turns: a task runs until it awaits, and there are
no priorities. To make "highest priority" real, each time-critical task gets its own
**interrupt executor**:

| Task | Executor | NVIC priority |
|---|---|---|
| `sensor_task` | `InterruptExecutor` on the UART4 vector | 6 (more urgent) |
| `filter_task` | `InterruptExecutor` on the UART5 vector | 7 |
| `net_task` | thread mode (`#[embassy_executor::main]`) | none (least urgent) |

- **How preemption works:** an interrupt executor runs its tasks inside an interrupt
  handler, so the NVIC preempts lower-priority code to run it. The sensor task
  interrupts an FFT in progress, and both interrupt the network task, even during its
  long blocking SPI exchanges with the Wi-Fi module.
- **Unused vectors:** UART4 and UART5 aren't used on this board; their vectors only
  host the executors.
- **Shared queues:** queues between executors use `CriticalSectionRawMutex`. Lab 2's
  `ThreadModeRawMutex` is only valid within one executor.
- **The timer:** the sensor task is triggered by a timer: `Ticker` is backed by
  embassy's time driver, a hardware timer compare interrupt. That interrupt keeps its
  reset priority, 0, above both executors, so a running FFT can't delay a tick.
- **Tick rate:** embassy's time tick is 1 MHz. At the usual 32,768 Hz, 10 ms rounds to
  328 ticks, which is 99.9 Hz instead of 100 Hz.

```
sensor_task --RAW(16)--> filter_task --SAMPLES(64)--> net_task --Wi-Fi--> PC
                                     \--SPECTRA(1)--/
```

## Wire format

Newline-delimited JSON, as in lab 2. There are two kinds of line:

```text
{"seq":812,"t":8120,"raw":[-12,8,1003],"flt":[-10,7,1001]}
{"fft":"x","kind":"raw","seq":6,"fs":100,"n":256,"amp":[0,31,...]}
```

- **Sample lines:** 100 per second, in mg.
- **Spectrum lines:** every 1.28 s the board sends six, one per axis and kind (`raw` or
  `flt`). Each holds the 128 amplitudes from 0 to 50 Hz, in 0.1 mg. Bin k is at
  k × 100/256 Hz.
- **One line per send:** each line goes out in one Wi-Fi send. The driver pads
  odd-length sends with a newline, which would break a line split across two sends.

## Run it

Use the same steps as lab 2: a 2.4 GHz WPA2 network that the PC can reach, with
credentials entered at build time.

**1. Flash the board with your network credentials** (zsh-safe):

```sh
cd firmware
printf 'SSID: '; read -r WIFI_SSID
printf 'Password: '; stty -echo; read -r WIFI_PASSWORD; stty echo; echo
export WIFI_SSID WIFI_PASSWORD
cargo run --release
```

Wait for `on the PC:  cargo run --release -- <ip>:5000`. Without `WIFI_SSID` the
firmware runs in **diagnostic mode**: the tasks still run, a Wi-Fi scan runs every
20 s, and the strongest spectrum peak per axis is printed instead of being sent.

**2. Start the GUI on the PC:**

```sh
cd host
cargo run --release -- <board-ip>
cargo run --release -- <board-ip> --print     # no GUI: samples plus spectrum peaks on stdout
```

**3. Try it.** Tilt the board slowly: the raw and filtered traces move together, and
both spectra show energy below 5 Hz. Then tap the board or shake it fast. The raw
trace gets spiky and its spectrum gains energy above the orange 5 Hz cutoff line,
while the filtered trace stays smooth and its spectrum stays low there.

**Without the board:**

```sh
cd host
cargo run --release --bin mock_board          # terminal 1: fake board on 127.0.0.1:5000
cargo run --release -- 127.0.0.1              # terminal 2: GUI
```

`mock_board` produces slow motion plus 12 Hz and 20 Hz vibrations, and runs them
through the same `dsp` crate as the firmware.

## Results (2026-11-12)

**`dsp` unit tests (`cargo test` in `dsp/`), all 5 pass:**

- A 12.5 Hz, 100 mg sine peaks in bin 32 at 100 mg, and a constant input gives an
  empty spectrum.
- The filter's gain is 1.0 at 1 Hz and −3 dB at 5 Hz, and 20 Hz is cut by more than
  20 dB.

**Mock board through the same code:**

| Signal | Raw | Filtered | Gain | Theory (bilinear Butterworth) |
|---|---|---|---|---|
| x, 0.5 Hz | 300 mg | 300 mg | 1.0 | 1.0 |
| y, 2 Hz | 150 mg | 148 mg | 0.99 | 0.99 |
| z, 3 Hz | 95 mg | 90 mg | 0.94 | 0.94 |
| x, 12 Hz | 80 mg | 13 mg | 0.16 | 0.158 |
| y, 20 Hz | 60 mg | 3 mg | 0.048 | 0.047 |

**On the board (diagnostic mode, over 60 s):**

| Measurement | Result |
|---|---|
| Sampling | 100 Hz; 0 samples dropped between the sensor and filter tasks |
| Six-FFT frame (all spectra for one window) | 3.78 ms in the worst case, once every 1.28 s |
| Sensor tick, worst lateness per 10 s | **6–7 µs**, including the windows with a Wi-Fi scan (a long blocking SPI exchange in the network task) |

**End to end:** the Wi-Fi run with the GUI showing real data was done later and
worked. No figures from that run are recorded here.

### A pitfall this lab ran into: logging can defeat priorities

The first version printed the scan's access-point list at `info` level. In every
10-second window containing a scan, the sensor task's worst lateness jumped to
**36–91 ms**. Windows without a scan stayed at 6 µs.

defmt-rtt writes each log message with interrupts disabled, and with probe-rs
attached it waits for the PC to make room in the buffer. So twenty long log lines from
the *lowest*-priority task blocked the *highest*-priority one.

The list is now printed at `debug` level, and lateness stays at 7 µs. The rule: keep
logging out of busy loops and long listings in any firmware with real-time tasks.

## Troubleshooting

Same as lab 2 (network, credentials, client isolation), plus:

| Symptom | Likely cause |
|---|---|
| `dropped before the filter` above 0 | Something is starving the filter task; check for new long critical sections or logging. |
| `dropped on board` rising in the GUI | Wi-Fi throughput is too low for 100 samples/s plus spectra; check signal strength. |
| Spectra flat near 0 | The board is still: only sensor noise (about 0.1–1 mg) remains once gravity is removed. Move it. |
| Sensor lateness in the milliseconds | Probably logging; see the pitfall above. |

**Security note:** the Wi-Fi password is stored in plain text in the firmware ELF and
in flash. Do not commit or share `firmware/target/`.
