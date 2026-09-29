# Lab 2 — LSM6DSL over Wi-Fi to a Rust GUI (B-L475E-IOT01A)

The board reads the LSM6DSL accelerometer/gyroscope at 50 Hz and serves the
samples over Wi-Fi as a **TCP server** (ISM43362 module). A Rust/egui desktop
**client** on the PC plots them live. Optional part: the LSM6DSL
significant-motion detector raises INT1 → PD11 → EXTI, and the PC shows a red
banner plus an event log.

```
firmware/   embassy firmware for the board (thumbv7em-none-eabihf)
host/       egui client + mock_board (runs on the PC)
REPORT.md   architecture, pin map, protocol, CMSIS / Cube HAL / Rust comparison
```

## Before you start

- The board is plugged in over the ST-LINK USB port, and `probe-rs list` shows
  it without "(inaccessible)". Close any STM32CubeIDE debug session, since only
  one program can own the ST-LINK.
- You need a **2.4 GHz WPA2** (or open) network. The ISM43362 cannot join
  5 GHz-only or WPA3-only networks. A phone hotspot set to 2.4 GHz works.
- The PC must be able to reach the board's IP: same LAN, and no "client/AP
  isolation" (guest networks usually have it on).

## Run it, step by step

**1. Optional: check the hardware without Wi-Fi credentials.** This flashes a
diagnostic build that reads the IMU and scans for access points.

```sh
cd firmware
cargo run --release
```

Expect `LSM6DSL ready …`, `eS-WiFi module: ISM43362-M3G-L44-SPI,C3.5…`, then a
list of visible access points. If your SSID is not in the list, the board
cannot join it. Press Ctrl-C to detach (the board keeps running).

**2. Flash with your network credentials.** They are compiled in from
environment variables. Typing them at a prompt keeps the password out of your
shell history. This form works in both zsh and bash; `read -p` does not,
because zsh reads `-p` as "read from a coprocess" and leaves the variables empty.

```sh
cd firmware
printf 'SSID: '; read -r WIFI_SSID
printf 'Password: '; stty -echo; read -r WIFI_PASSWORD; stty echo; echo
export WIFI_SSID WIFI_PASSWORD
echo "SSID=[$WIFI_SSID]  password length ${#WIFI_PASSWORD}"   # check: prints no secret
cargo run --release
```

The build refuses empty or impossible values, such as an empty SSID or a WPA2
password shorter than 8 characters, and says which variable is wrong.

Optional variables: `WIFI_SECURITY` (0 open, 3 WPA2 by default, 4 WPA/WPA2
mixed) and `LAB2_PORT` (5000 by default). Wait for these lines:

```
joining "YourSSID" (security 3) ...
listening on 192.168.1.57:5000
on the PC:  cargo run --release -- 192.168.1.57:5000
```

LD2 (green user LED) blinks while the board waits for a client. Leave this terminal open to keep watching the logs.

**3. Start the client on the PC,** in a second terminal, with the address from
step 2:

```sh
cd host
cargo run --release -- 192.168.1.57
```

The first build takes about a minute and a half. The status bar turns green,
LED2 stays solid, and the plots start moving at about 50 samples/s.

**4. Trigger significant motion.** Move the board up and down in a walking
rhythm for a few seconds. The detector counts steps, so steady shaking works
better than a single jolt. LD1 lights for one second, the firmware logs
`significant motion #N`, and the GUI shows the red banner and logs the event.

**5. Stop.** Close the window. The board drops the client and goes back to
waiting; you can reconnect at any time.

### Without the board

```sh
cd host
cargo run --release --bin mock_board          # terminal 1: fake board on 127.0.0.1:5000
cargo run --release -- 127.0.0.1              # terminal 2: GUI
```

### Connectivity checks without the GUI

```sh
cargo run --release -- 192.168.1.57 --print   # parsed samples on stdout
nc 192.168.1.57 5000                          # the raw JSON lines
```

## What the LEDs mean

| LED | Meaning |
|---|---|
| LD2 blinking | Joined Wi-Fi, waiting for a client |
| LD2 solid | Client connected, streaming |
| LD2 off | Not joined yet, or recovering (see the RTT log) |
| LD1 on for 1 s | Significant motion detected |

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| ``eS-WiFi `C0` failed: Module`` before each reset | The join was refused: wrong password, a 5 GHz- or WPA3-only network, an enterprise network (eduroam, ntu_peap), or wrong `WIFI_SECURITY` |
| Another command named in ``eS-WiFi `…` failed`` | Note the command and the module's reply printed after it; that pinpoints the step |
| `Wi-Fi: Timeout …` right after reset | Module not answering on SPI: power-cycle the board |
| Client stuck on "connecting", board shows `listening on` | PC and board are not on the same reachable network, or the AP isolates clients |
| `bad lines` counter rising in the GUI | Wrong port, or something other than the board is answering |
| No motion events | Shake in a steady rhythm for several seconds, or lower `SIGNIFICANT_MOTION_STEPS` in `firmware/src/lsm6dsl.rs` |
| `probe-rs` reports the probe busy | Close STM32CubeIDE, or any other probe-rs or OpenOCD session |

Set `DEFMT_LOG=debug` in `firmware/.cargo/config.toml` for more detail. Once
flashed, the board also runs on plain USB power without probe-rs; the IP
address is then only visible in your router's DHCP list, so note it from the
RTT log.

**Security note:** the Wi-Fi password is stored in plain text in the firmware
ELF and in flash. Do not commit or share `firmware/target/`.
