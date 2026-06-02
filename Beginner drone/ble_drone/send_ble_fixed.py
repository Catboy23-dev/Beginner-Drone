#!/usr/bin/env python3
"""
send_ble_autocenter_telem_fixed.py
Keyboard -> BLE control packets for ESP32-DRONE + optional telemetry (motors)

Fixes vs older versions:
- Works with Bleak where BleakScanner.discover(return_adv=True) returns a *dict* (Bleak >= 0.20+).
- Works with Bleak where BleakClient.get_services() is missing (Bleak >= 0.22+).
- One-line UI (no terminal spam) during flight; prints device list only on scan failure.

Tested assumptions:
- Control CHAR is WRITE/WRITE_NO_RESP
- Telemetry CHAR is NOTIFY (optional)
"""

import asyncio
import sys
import time
import termios
import tty
import select
from dataclasses import dataclass
from typing import Optional, Tuple, Any

from bleak import BleakClient, BleakScanner

# ---------------- User settings ----------------
DEVICE_NAME = "ESP32-DRONE"

# Must match your ESP32 sketch
SERVICE_UUID     = "12345678-1234-1234-1234-1234567890ab"
CTRL_CHAR_UUID   = "abcd1234-5678-90ab-cdef-1234567890ab"
TELEM_CHAR_UUID  = "abcd1234-5678-90ab-cdef-1234567890ac"

SEND_HZ = 50.0
DT = 1.0 / SEND_HZ

# Bleak on macOS uses UUID-like "addresses". If you already know it, hardcode here:
HARD_CODE_ADDRESS: str = ""  # e.g. "FE0C6A8A-9E0A-78AA-5E7E-7A3455FF8F7D"

SCAN_TIMEOUT_S = 10.0

# Keep UI to a single updating line
ONE_LINE_UI = True

# If Arduino characteristic has PROPERTY_WRITE_NR -> use response=False
WRITE_WITH_RESPONSE = False

# Auto-center keyboard yaw (returns to 0 when you release keys)
AUTO_CENTER_YAW = True
YAW_RETURN_STEP = 3  # stick units per loop tick (~50Hz)

# ---------------- Packet format ----------------
# [0]  0xAA
# [1]  throttle (0..255)
# [2]  roll     (int8 -100..100)
# [3]  pitch    (int8 -100..100)
# [4]  yaw      (int8 -100..100)
# [5]  armed    (0 or 1)
# [6]  reserved
# [7]  reserved (constant 2)
# [8]  crc = XOR of bytes [0..7]
# [9]  0x55
def make_packet(thr: int, roll: int, pitch: int, yaw: int, armed: bool) -> bytearray:
    def clamp(v, lo, hi):
        return lo if v < lo else hi if v > hi else v

    thr = clamp(int(thr), 0, 255)
    roll = clamp(int(roll), -100, 100)
    pitch = clamp(int(pitch), -100, 100)
    yaw = clamp(int(yaw), -100, 100)

    data = bytearray(10)
    data[0] = 0xAA
    data[1] = thr
    data[2] = roll & 0xFF
    data[3] = pitch & 0xFF
    data[4] = yaw & 0xFF
    data[5] = 1 if armed else 0
    data[6] = 0
    data[7] = 2

    crc = 0
    for i in range(8):
        crc ^= data[i]
    data[8] = crc
    data[9] = 0x55
    return data


# ---------------- Keyboard (raw mode) ----------------
class RawKeyboard:
    """cbreak mode: read single keys without Enter."""
    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, exc_type, exc, tb):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def read_char_nonblocking(self) -> Optional[str]:
        r, _, _ = select.select([sys.stdin], [], [], 0)
        if r:
            return sys.stdin.read(1)
        return None


@dataclass
class Sticks:
    thr: int = 0
    roll: int = 0
    pitch: int = 0
    yaw: int = 0
    armed: bool = False


def _ui_line(msg: str):
    """One-line status update without spamming."""
    if not ONE_LINE_UI:
        print(msg)
        return
    # clear line + carriage return
    sys.stdout.write("\r\033[2K" + msg)
    sys.stdout.flush()


def print_controls():
    if ONE_LINE_UI:
        # Keep it minimal; user asked "no spam"
        print("Keys: Space arm/disarm | W/S thr | J/L roll | I/K pitch | A/D yaw | X thr=0 | C center | Q quit")
    else:
        print()
        print("Controls:")
        print("  Space : ARM/DISARM toggle (forces THR=0 when arming)")
        print("  W/S   : throttle + / -")
        print("  J/L   : roll  - / +")
        print("  I/K   : pitch + / -")
        print("  A/D   : yaw   - / +")
        print("  X     : throttle = 0")
        print("  C     : center roll/pitch/yaw = 0")
        print("  Q     : quit (sends DISARM burst)")
        print()


def _normalize_discover_return(obj: Any) -> list[Tuple[Any, Any]]:
    """
    Normalize BleakScanner.discover(return_adv=True) across Bleak versions.

    - Some versions return: dict[address] -> (BLEDevice, AdvertisementData)
    - Some return: list[(BLEDevice, AdvertisementData)]
    - Without return_adv, returns: list[BLEDevice]
    """
    pairs: list[Tuple[Any, Any]] = []

    if obj is None:
        return pairs

    # dict: keys are addresses, values are typically (device, adv)
    if isinstance(obj, dict):
        for v in obj.values():
            if isinstance(v, tuple) and len(v) >= 2 and hasattr(v[0], "address"):
                pairs.append((v[0], v[1]))
            elif hasattr(v, "address"):
                pairs.append((v, None))
        return pairs

    # list/tuple
    if isinstance(obj, (list, tuple)):
        for item in obj:
            if isinstance(item, tuple):
                # (device, adv) or other variants
                if len(item) >= 2 and hasattr(item[0], "address"):
                    pairs.append((item[0], item[1]))
                else:
                    # try to find a BLEDevice-like element
                    dev = next((x for x in item if hasattr(x, "address")), None)
                    adv = next((x for x in item if hasattr(x, "service_uuids")), None)
                    if dev is not None:
                        pairs.append((dev, adv))
            else:
                if hasattr(item, "address"):
                    pairs.append((item, None))
        return pairs

    # unknown type
    return pairs


async def find_device_address(timeout: float = SCAN_TIMEOUT_S) -> Optional[str]:
    if HARD_CODE_ADDRESS:
        return HARD_CODE_ADDRESS

    # Quick path (Bleak provides helpers)
    try:
        dev = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=timeout)
        if dev is not None:
            return dev.address
    except Exception:
        pass

    # Full discover (try to get adv too)
    adv_result = None
    devices_result = None
    try:
        adv_result = await BleakScanner.discover(timeout=timeout, return_adv=True)
    except TypeError:
        devices_result = await BleakScanner.discover(timeout=timeout)
    except Exception:
        devices_result = await BleakScanner.discover(timeout=timeout)

    pairs = _normalize_discover_return(adv_result if adv_result is not None else devices_result)

    # 1) Exact name
    for d, _adv in pairs:
        if (getattr(d, "name", None) or "").strip() == DEVICE_NAME:
            return d.address

    # 2) Fuzzy name contains (mac sometimes truncates)
    want = DEVICE_NAME.lower()
    for d, _adv in pairs:
        n = (getattr(d, "name", None) or "").strip().lower()
        if n and want in n:
            return d.address

    # 3) Service UUID in advertisement
    for d, adv in pairs:
        uuids = getattr(adv, "service_uuids", None) if adv is not None else None
        if uuids and any(u.lower() == SERVICE_UUID.lower() for u in uuids):
            return d.address

    # Not found: show what we saw (only on failure)
    print(f"ERROR: device '{DEVICE_NAME}' not found.")
    if not pairs:
        print("No BLE advertisements were captured. Try: power-cycle ESP32, move closer, ensure it's not already connected.")
        return None

    print("Devices seen (copy address into HARD_CODE_ADDRESS if needed):")
    for d, adv in pairs[:40]:
        name = (getattr(d, "name", None) or "").strip()
        addr = getattr(d, "address", "<?>")
        uuids = getattr(adv, "service_uuids", None) if adv is not None else None
        if uuids:
            uu = ",".join(uuids[:3]) + ("..." if len(uuids) > 3 else "")
            print(f"  {addr}  name={name!r}  uuids={uu}")
        else:
            print(f"  {addr}  name={name!r}")
    return None


async def discover_services_compat(client: BleakClient):
    """
    Bleak compatibility shim:
    - Bleak < 0.22: await client.get_services()
    - Bleak >= 0.22: get_services() removed; services are usually populated after connect
    """
    if hasattr(client, "get_services"):
        try:
            await client.get_services()
        except Exception:
            pass
    else:
        # Give CoreBluetooth a moment to finish resolving services
        for _ in range(5):
            if getattr(client, "services", None):
                break
            await asyncio.sleep(0.2)
    return getattr(client, "services", None)


async def write_packet(client: BleakClient, pkt: bytearray):
    await client.write_gatt_char(CTRL_CHAR_UUID, pkt, response=WRITE_WITH_RESPONSE)


async def disarm_burst(client: BleakClient, bursts: int = 12, delay_s: float = 0.02):
    pkt = make_packet(0, 0, 0, 0, False)
    for _ in range(bursts):
        try:
            await write_packet(client, pkt)
        except Exception:
            break
        await asyncio.sleep(delay_s)


# ---------------- Telemetry parsing ----------------
_last_telem = {
    "t": 0.0,
    "armed": 0,
    "link": 0,
    "thr": 0,
    "roll": 0.0,
    "pitch": 0.0,
    "gz": 0.0,
    "m": (0, 0, 0, 0),
}

def _parse_i16(lo: int, hi: int) -> int:
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v

def on_telem(_: int, data: bytearray):
    # Expected 19 bytes: AB ... BA
    if not data or len(data) < 19:
        return
    if data[0] != 0xAB or data[18] != 0xBA:
        return
    # CRC XOR [0..16] stored in [17]
    crc = 0
    for i in range(17):
        crc ^= data[i]
    if crc != data[17]:
        return

    flags = data[1]
    thr = data[2]
    roll = _parse_i16(data[3], data[4]) / 10.0
    pitch = _parse_i16(data[5], data[6]) / 10.0
    gz = _parse_i16(data[7], data[8]) / 10.0
    m1 = (data[10] << 8) | data[9]
    m2 = (data[12] << 8) | data[11]
    m3 = (data[14] << 8) | data[13]
    m4 = (data[16] << 8) | data[15]

    _last_telem.update({
        "t": time.monotonic(),
        "armed": 1 if (flags & 0x01) else 0,
        "link": 1 if (flags & 0x02) else 0,
        "thr": thr,
        "roll": roll,
        "pitch": pitch,
        "gz": gz,
        "m": (m1, m2, m3, m4),
    })


def _format_status(state: Sticks) -> str:
    age = time.monotonic() - _last_telem["t"]
    telem_ok = age < 0.5
    m1, m2, m3, m4 = _last_telem["m"]
    if telem_ok:
        return (f"ARM={int(state.armed)} THR={state.thr:3d} R={state.roll:4d} P={state.pitch:4d} Y={state.yaw:4d} | "
                f"telem thr={_last_telem['thr']:3d} r={_last_telem['roll']:+5.1f} p={_last_telem['pitch']:+5.1f} gz={_last_telem['gz']:+6.1f} | "
                f"m=[{m1:4d},{m2:4d},{m3:4d},{m4:4d}]")
    else:
        return (f"ARM={int(state.armed)} THR={state.thr:3d} R={state.roll:4d} P={state.pitch:4d} Y={state.yaw:4d} | telem=OFF")


async def main():
    address = await find_device_address(timeout=SCAN_TIMEOUT_S)
    if not address:
        return

    print(f"Connecting to {address} ...")
    client = BleakClient(address, timeout=10.0)

    try:
        await client.connect()
        if not client.is_connected:
            print("ERROR: could not connect.")
            return

        services = await discover_services_compat(client)
        if services and services.get_characteristic(CTRL_CHAR_UUID) is None:
            print("ERROR: control characteristic not found. Check CTRL_CHAR_UUID in ESP32 code.")
            return

        # Try start telemetry notifications (optional)
        telem_available = False
        try:
            if services and services.get_characteristic(TELEM_CHAR_UUID) is not None:
                await client.start_notify(TELEM_CHAR_UUID, on_telem)
                telem_available = True
        except Exception:
            telem_available = False

        print(f"Connected. TX={SEND_HZ:.0f}Hz write_response={'ON' if WRITE_WITH_RESPONSE else 'OFF'} telem={'ON' if telem_available else 'OFF'}")
        print_controls()

        state = Sticks()
        thr_step = 5
        stick_step = 5

        next_send = time.monotonic()

        with RawKeyboard() as kb:
            while True:
                # ---- key handling ----
                ch = kb.read_char_nonblocking()
                if ch:
                    c = ch.lower()
                    if c == "q":
                        _ui_line("Quit -> DISARM burst...")
                        state.armed = False
                        state.thr = 0
                        await disarm_burst(client)
                        break

                    elif c == " ":
                        if not state.armed:
                            state.thr = 0
                        state.armed = not state.armed

                    elif c == "w":
                        state.thr = min(255, state.thr + thr_step)
                    elif c == "s":
                        state.thr = max(0, state.thr - thr_step)
                    elif c == "x":
                        state.thr = 0

                    elif c == "j":
                        state.roll = max(-100, state.roll - stick_step)
                    elif c == "l":
                        state.roll = min(100, state.roll + stick_step)

                    elif c == "i":
                        state.pitch = min(100, state.pitch + stick_step)
                    elif c == "k":
                        state.pitch = max(-100, state.pitch - stick_step)

                    elif c == "a":
                        state.yaw = max(-100, state.yaw - stick_step)
                    elif c == "d":
                        state.yaw = min(100, state.yaw + stick_step)

                    elif c == "c":
                        state.roll = 0
                        state.pitch = 0
                        state.yaw = 0

                # auto-center yaw
                if AUTO_CENTER_YAW and state.yaw != 0:
                    if state.yaw > 0:
                        state.yaw = max(0, state.yaw - YAW_RETURN_STEP)
                    else:
                        state.yaw = min(0, state.yaw + YAW_RETURN_STEP)

                # ---- send loop ----
                now = time.monotonic()
                if now >= next_send:
                    pkt = make_packet(state.thr, state.roll, state.pitch, state.yaw, state.armed)
                    try:
                        await write_packet(client, pkt)
                    except Exception as e:
                        print("\nERROR: write failed:", e)
                        break
                    next_send += DT
                    # UI update at same rate but one line
                    _ui_line(_format_status(state))

                await asyncio.sleep(0.001)

    finally:
        try:
            if client.is_connected:
                try:
                    await client.stop_notify(TELEM_CHAR_UUID)
                except Exception:
                    pass
                await client.disconnect()
        except Exception:
            pass
        if ONE_LINE_UI:
            print()  # move to next line cleanly


if __name__ == "__main__":
    asyncio.run(main())
