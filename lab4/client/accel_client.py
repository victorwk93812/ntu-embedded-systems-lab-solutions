#!/usr/bin/env python3
"""Lab 4 BLE client for the Raspberry Pi 5.

Connects to the STM32 (B-L475E-IOT01A) GATT server, subscribes to the
acceleration characteristic, and sets the sampling frequency by writing the
frequency characteristic.

GATT layout served by the STM32 firmware (../firmware/src/ble.rs):

    Service  Accelerometer       5c3a0001-6c2b-4c19-9a43-3e4a5a6f1d10
      (a)    Acceleration        5c3a0002-...  READ, NOTIFY   x, y, z: int16 LE, mg
      (b)    Sampling frequency  5c3a0003-...  READ, WRITE    uint16 LE, Hz (1..50)

Usage (inside the bleak virtualenv on the Pi):

    python accel_client.py                     # stream until Ctrl-C, type "f 20" to change rate
    python accel_client.py --freq 25 --duration 10
    python accel_client.py --sweep 1,5,10,20,50,500
"""

from __future__ import annotations

import argparse
import asyncio
import math
import struct
import sys
import time
from collections import deque

from bleak import BleakClient, BleakScanner
from bleak.backends.characteristic import BleakGATTCharacteristic

SERVICE_UUID = "5c3a0001-6c2b-4c19-9a43-3e4a5a6f1d10"
ACCEL_UUID = "5c3a0002-6c2b-4c19-9a43-3e4a5a6f1d10"
FREQ_UUID = "5c3a0003-6c2b-4c19-9a43-3e4a5a6f1d10"
DEFAULT_NAME = "STM32-ACC"


def stamp() -> str:
    t = time.time()
    return time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t % 1 * 1000):03d}"


class RateMeter:
    """Notification rate over a sliding window of host arrival times."""

    def __init__(self, window_s: float = 2.0) -> None:
        self.window_s = window_s
        self.times: deque[float] = deque()
        self.total = 0

    def add(self) -> None:
        now = time.monotonic()
        self.times.append(now)
        self.total += 1
        while self.times and now - self.times[0] > self.window_s:
            self.times.popleft()

    def rate(self) -> float:
        if len(self.times) < 2:
            return 0.0
        span = self.times[-1] - self.times[0]
        return (len(self.times) - 1) / span if span > 0 else 0.0


async def find_board(name: str, address: str | None, timeout: float):
    if address:
        print(f"scanning for {address} ...")
        device = await BleakScanner.find_device_by_address(address, timeout=timeout)
    else:
        print(f'scanning for "{name}" ...')
        device = await BleakScanner.find_device_by_name(name, timeout=timeout)
    if device is None:
        sys.exit("board not found: is it advertising (firmware log says 'advertising')?")
    return device


async def read_freq(client: BleakClient) -> int:
    data = await client.read_gatt_char(FREQ_UUID)
    return struct.unpack_from("<H", data)[0]


async def write_freq(client: BleakClient, hz: int) -> int:
    """Write the sampling frequency and return the value the board applied."""
    await client.write_gatt_char(FREQ_UUID, struct.pack("<H", hz), response=True)
    await asyncio.sleep(0.2)  # the board writes back the clamped value
    return await read_freq(client)


def make_printer(meter: RateMeter, quiet: bool):
    def on_accel(_char: BleakGATTCharacteristic, data: bytearray) -> None:
        meter.add()
        if quiet:
            return
        x, y, z = (v / 1000 for v in struct.unpack_from("<hhh", data))
        mag = math.sqrt(x * x + y * y + z * z)
        print(
            f"{stamp()}  ax {x:+.3f}  ay {y:+.3f}  az {z:+.3f} g   |a| {mag:.3f} g   "
            f"({meter.rate():5.1f} Hz)",
            flush=True,
        )

    return on_accel


async def stream(client: BleakClient, args, disconnected: asyncio.Event) -> None:
    """Print notifications; read 'f <hz>' commands from a terminal."""
    meter = RateMeter()
    commands: asyncio.Queue[str] = asyncio.Queue()
    loop = asyncio.get_running_loop()
    interactive = sys.stdin.isatty()
    if interactive:
        loop.add_reader(sys.stdin, lambda: commands.put_nowait(sys.stdin.readline()))
        print('type "f <hz>" + Enter to change the sampling frequency, "q" to quit')

    await client.start_notify(ACCEL_UUID, make_printer(meter, args.quiet))
    deadline = time.monotonic() + args.duration if args.duration else None
    try:
        while not disconnected.is_set():
            remaining = None if deadline is None else deadline - time.monotonic()
            if remaining is not None and remaining <= 0:
                break
            try:
                line = await asyncio.wait_for(commands.get(), timeout=min(remaining or 1.0, 1.0))
            except asyncio.TimeoutError:
                continue
            words = line.split()
            if not words:
                continue
            if words[0] in ("q", "quit"):
                break
            hz_text = words[1] if words[0] == "f" and len(words) > 1 else words[0]
            try:
                hz = int(hz_text)
            except ValueError:
                print('expected "f <hz>" or "q"')
                continue
            applied = await write_freq(client, hz)
            print(f">>> requested {hz} Hz, board applied {applied} Hz")
    finally:
        if interactive:
            loop.remove_reader(sys.stdin)
        if client.is_connected:
            await client.stop_notify(ACCEL_UUID)
    print(f"received {meter.total} notifications")


async def sweep(client: BleakClient, freqs: list[int], dwell: float) -> None:
    """Set each frequency, count notifications, compare with what was applied."""
    meter = RateMeter(window_s=dwell)
    await client.start_notify(ACCEL_UUID, make_printer(meter, quiet=True))
    rows = []
    for hz in freqs:
        applied = await write_freq(client, hz)
        await asyncio.sleep(1.0)  # let the new rate settle
        start = meter.total
        await asyncio.sleep(dwell)
        measured = (meter.total - start) / dwell
        rows.append((hz, applied, measured))
        print(f"requested {hz:>4} Hz  applied {applied:>3} Hz  measured {measured:6.2f} Hz", flush=True)
    await client.stop_notify(ACCEL_UUID)

    print("\nrequested  applied  measured  error")
    for hz, applied, measured in rows:
        err = (measured - applied) / applied * 100 if applied else float("nan")
        print(f"{hz:>9}  {applied:>7}  {measured:8.2f}  {err:+5.1f}%")


async def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default=DEFAULT_NAME, help=f"advertised name (default {DEFAULT_NAME})")
    ap.add_argument("--address", help="connect to this BLE address instead of searching by name")
    ap.add_argument("--freq", type=int, help="sampling frequency to set after connecting, Hz")
    ap.add_argument("--duration", type=float, help="stop streaming after this many seconds")
    ap.add_argument("--quiet", action="store_true", help="do not print every sample")
    ap.add_argument("--sweep", help="comma-separated frequencies to test, e.g. 1,5,10,20,50")
    ap.add_argument("--dwell", type=float, default=5.0, help="seconds per sweep step (default 5)")
    ap.add_argument("--scan-timeout", type=float, default=15.0)
    ap.add_argument("--connect-timeout", type=float, default=30.0, help="seconds to keep retrying the connection")
    args = ap.parse_args()

    device = await find_board(args.name, args.address, args.scan_timeout)
    disconnected = asyncio.Event()
    state = "connecting"  # -> "linked" -> "closing"

    def on_disconnect(_client: BleakClient) -> None:
        # BlueZ also reports every failed attempt inside connect() here (bleak retries
        # them, e.g. HCI 0x3e "connection failed to be established"); only a drop of
        # the established link counts.
        if state == "connecting":
            print("connection attempt failed, retrying ...", flush=True)
        elif state == "linked":
            print("board disconnected")
            disconnected.set()

    client = BleakClient(device, disconnected_callback=on_disconnect, timeout=args.connect_timeout)
    try:
        await client.connect()
    except (asyncio.TimeoutError, TimeoutError):
        sys.exit(
            f"could not connect within {args.connect_timeout:.0f} s. The board answers scans but "
            "not connection requests: usually 2.4 GHz congestion. Move the Pi and the board "
            "closer, or take the Pi's Wi-Fi off 2.4 GHz."
        )
    state = "linked"
    try:
        print(f"connected to {device.name} [{device.address}]")
        if client.services.get_service(SERVICE_UUID) is None:
            sys.exit(
                "accelerometer service not found. If the firmware changed its GATT layout, "
                f"clear BlueZ's cache: bluetoothctl remove {device.address}"
            )
        print(f"current sampling frequency: {await read_freq(client)} Hz")

        if args.sweep:
            await sweep(client, [int(f) for f in args.sweep.split(",")], args.dwell)
            return
        if args.freq is not None:
            applied = await write_freq(client, args.freq)
            print(f"requested {args.freq} Hz, board applied {applied} Hz")
        await stream(client, args, disconnected)
    finally:
        state = "closing"
        await client.disconnect()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\ninterrupted")
