# Lab 4 — BLE GATT accelerometer service (B-L475E-IOT01A server, RPi 5 client)

The STM32 board is a BLE **GATT server**. Its accelerometer service has two
characteristics. **(a)** holds the latest 3-axis acceleration and is
**notified** to the client on every sample. **(b)** holds the sampling
frequency, which the client **writes** to change how often the STM32 samples.
The Raspberry Pi 5 is the **client**.

```
firmware/   Rust (embassy) server for the board
client/     Python (bleak) client for the Pi
```

## GATT layout

| Item | UUID | Properties | Value |
|---|---|---|---|
| Service "Accelerometer" | `5c3a0001-6c2b-4c19-9a43-3e4a5a6f1d10` | primary | — |
| (a) Acceleration | `5c3a0002-6c2b-4c19-9a43-3e4a5a6f1d10` | read, notify | 6 bytes: x, y, z as `int16` little-endian, in **mg** |
| (b) Sampling frequency | `5c3a0003-6c2b-4c19-9a43-3e4a5a6f1d10` | read, write, write without response | `uint16` little-endian, in **Hz** |

- The board advertises as **`STM32-ACC`**. Its public address is `02:80:E1:xx:yy:zz`,
  with the last three bytes derived from the STM32's unique ID so that several
  boards in one room do not collide.
- The sampling frequency starts at **10 Hz**. Writes are clamped to **1–50 Hz**,
  and the characteristic is rewritten with the applied value, so a read-back
  shows what is in effect. The setting survives reconnections until the board
  resets.
- The accelerometer's internal data rate follows the sampling frequency: 12.5,
  26, 52 or 104 Hz, always at least twice the sampling rate. Range is ±2 g.

## How it works

```
LSM6DSL --I2C2--> sensor_task --SAMPLES channel--> ble_task --SPI3--> SPBTLE-RF (BlueNRG-MS) ~~BLE~~> Pi
                      ^                                |
                      +------ FREQ_HZ signal <---------+  (client wrote characteristic b)
```

The board's Bluetooth module, an ST **SPBTLE-RF**, is a BlueNRG-MS *network
processor*: it runs the whole BLE stack, including the GATT server and its
attribute table. The STM32 builds the service with ST's vendor commands, pushes
values into it, and receives events back, all over SPI. `firmware/src/bluenrg.rs`
is a small driver for that protocol, written from ST's C sources (STM32CubeL4
B-L475E-IOT01A BLE examples, X-CUBE-BLE1) and cross-checked against the `bluenrg`
Rust crate, Zephyr and Mbed.

- **`sensor_task`** owns the LSM6DSL. It samples on a `Ticker` and rebuilds the
  ticker when `FREQ_HZ` signals a new frequency.
- **`ble_task`** owns the module and LD2. It waits on whichever comes first, a
  new sample or a module event:
  - A **sample**, when a client is connected with notifications on, becomes
    `aci_gatt_update_char_value` on (a). The module sends the notification itself.
  - An **attribute-modified event** on (b)'s value clamps the frequency, signals
    the sensor task, and writes back the applied value. On (a)'s CCCD it records
    whether notifications are on.
  - **Disconnection** restarts advertising.
  - **Any module error** resets the module and builds the service again.

Pins, from ST's board files: SPI3 on PC10/PC11/PC12, module CS PD13, IRQ PE6
(EXTI9_5), RESET PA8. The Wi-Fi and sub-GHz chip selects, PE0 and PB5, are held
high so those devices stay off the shared bus. LD2 lights while a client is
connected.

## Run it

**1. Flash the board** (this PC, board on the ST-LINK USB port):

```sh
cd firmware
cargo run --release
```

Wait for `advertising as "STM32-ACC"`. Ctrl-C detaches; the board keeps running.

**2. Copy the client to the Pi:**

```sh
ssh jc@192.168.16.35 mkdir -p lab4
scp client/accel_client.py client/requirements.txt jc@192.168.16.35:lab4/
```

The Pi already has bleak in `~/ble-venv`. On a fresh Pi, create it with
`python3 -m venv ~/ble-venv && ~/ble-venv/bin/pip install -r ~/lab4/requirements.txt`.

**3. Run the client on the Pi:**

```sh
ssh -t jc@192.168.16.35
cd lab4
~/ble-venv/bin/python accel_client.py                   # stream; type "f 20" + Enter to change rate, "q" to quit
~/ble-venv/bin/python accel_client.py --freq 25 --duration 10
~/ble-venv/bin/python accel_client.py --sweep 1,5,10,20,50,500
```

Each notification prints as one line:

```
12:33:13.636  ax +0.142  ay +0.007  az +1.010 g   |a| 1.020 g   ( 10.3 Hz)
```

## Measured results (2026-10-15)

Module: BlueNRG-MS hw 0x31, stack 7.3.0. `--sweep 1,5,10,20,50,500 --dwell 5` on
the Pi 5:

| Requested | Applied | Measured |
|---|---|---|
| 1 Hz | 1 Hz | 1.00 Hz |
| 5 Hz | 5 Hz | 5.00 Hz |
| 10 Hz | 10 Hz | 10.00 Hz |
| 20 Hz | 20 Hz | 20.00 Hz |
| 50 Hz | 50 Hz | 50.00 Hz |
| 500 Hz | 50 Hz (clamped) | 49.80 Hz |

A board lying almost flat reads about (0.14, 0.01, 1.01) g. Disconnecting and
reconnecting works repeatedly; the board re-advertises each time.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `board not found` | Check the firmware log says `advertising`; the board must be within range. |
| `connection attempt failed, retrying ...` (a few is normal) or `could not connect within 30 s` | The Pi's connect request is not answered in time (HCI 0x3e, `le-connection-abort-by-local`). The Pi 5's Bluetooth shares one radio and antenna with its Wi-Fi, so a 2.4 GHz Wi-Fi link (e.g. a phone hotspot on channel 1) and a crowded room make this common. Use 5 GHz Wi-Fi or Ethernet on the Pi, or keep the hotspot away from it. |
| `accelerometer service not found` after changing the firmware's GATT layout | BlueZ caches GATT tables even for unpaired devices: `bluetoothctl remove 02:80:E1:xx:yy:zz` on the Pi. |
| `BLE: … resetting the module` in the firmware log | The module stopped answering; the firmware recovers by itself. Persistent repeats point at SPI wiring or another SPI3 device driving the bus. |
| Log shows `dropped` notifications on disconnect | The link could not keep up (TX pool full, status 0x64); lower the frequency. |

Set `DEFMT_LOG=debug` in `firmware/.cargo/config.toml` to also see writes to
attributes outside the service. BlueZ, for example, enables the GAP "Service
Changed" indication on every connection.
