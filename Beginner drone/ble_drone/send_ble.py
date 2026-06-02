#!/usr/bin/env python3
"""
send_ble.py — keyboard -> BLE packets for ESP32-DRONE

Fixes:
- Works with Bleak versions that do NOT have BLEDevice.metadata
- Forces service discovery after connect (prevents "Service Discovery has not been performed yet")
- Uses write-without-response by default (response=False) to match Arduino PROPERTY_WRITE_NR
- Sends DISARM burst before exit (Q)
"""

import asyncio
import sys
import time
import struct
import termios
import tty
import select
import shutil
from dataclasses import dataclass
from typing import Optional

from bleak import BleakClient, BleakScanner

SERVICE_UUID = "12345678-1234-1234-1234-1234567890ab"
CHAR_UUID    = "abcd1234-5678-90ab-cdef-1234567890ab"  # RX write
TELEM_UUID   = "abcd1234-5678-90ab-cdef-1234567890ac"  # notify
PID_UUID   = "abcd1234-5678-90ab-cdef-1234567890ae"  # pid tuning write
DEBUG_UUID = "abcd1234-5678-90ab-cdef-1234567890ad"  # debug notify
DEVICE_NAME  = "ESP32-DRONE"

SEND_HZ = 50.0
DT = 1.0 / SEND_HZ

# IMPORTANT:
# - If Arduino characteristic has PROPERTY_WRITE_NR -> use response=False
# - If Arduino characteristic ONLY has PROPERTY_WRITE -> use response=True
WRITE_WITH_RESPONSE = False


# ---------------- Packet format ----------------
# [0]  0xAA
# [1]  throttle (0..255)
# [2]  roll     (int8 -100..100)
# [3]  pitch    (int8 -100..100)
# [4]  yaw      (int8 -100..100)
# [5]  armed    (0 or 1)
# [6]  reserved
# [7]  reserved (we keep constant 2)
# [8]  crc = XOR of bytes [0..7]
# [9]  0x55
def make_packet(thr: int, roll: int, pitch: int, yaw: int, armed: bool) -> bytearray:
    def clamp(v, lo, hi):
        return lo if v < lo else hi if v > hi else v

    thr   = clamp(int(thr), 0, 255)
    roll  = clamp(int(roll), -100, 100)
    pitch = clamp(int(pitch), -100, 100)
    yaw   = clamp(int(yaw), -100, 100)
    armed_b = 1 if armed else 0

    data = bytearray(10)
    data[0] = 0xAA
    data[1] = thr
    data[2] = roll & 0xFF
    data[3] = pitch & 0xFF
    data[4] = yaw & 0xFF
    data[5] = armed_b
    data[6] = 0
    data[7] = 2  # keep constant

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

@dataclass
class Telemetry:
    armed: bool = False
    link_ok: bool = False
    thr: int = 0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    gz_dps: float = 0.0
    m1: int = 0
    m2: int = 0
    m3: int = 0
    m4: int = 0

def parse_telem(pkt: bytes) -> Optional[Telemetry]:
    if not pkt or len(pkt) != 19:
        return None
    if pkt[0] != 0xAB or pkt[18] != 0xBA:
        return None
    crc = 0
    for b in pkt[:17]:
        crc ^= b
    if crc != pkt[17]:
        return None

    flags = pkt[1]
    thr = pkt[2]

    def s16le(i):
        return int.from_bytes(pkt[i:i+2], byteorder="little", signed=True)

    def u16le(i):
        return int.from_bytes(pkt[i:i+2], byteorder="little", signed=False)

    r10  = s16le(3)
    p10  = s16le(5)
    gz10 = s16le(7)

    return Telemetry(
        armed=bool(flags & 0x01),
        link_ok=bool(flags & 0x02),
        thr=thr,
        roll_deg=r10 / 10.0,
        pitch_deg=p10 / 10.0,
        gz_dps=gz10 / 10.0,
        m1=u16le(9),
        m2=u16le(11),
        m3=u16le(13),
        m4=u16le(15),
    )


_LAST_STATUS_LEN = 0

def print_status(line: str):
    """Overwrite the same terminal line without wrapping.

    The "spam" you saw happens when the status text is longer than your terminal
    width: it wraps onto the next row, and then \r can only return to the start
    of the *current* row, leaving wrapped rows behind.

    Fix: truncate the line to (terminal_columns - 1) so it never wraps.
    """
    global _LAST_STATUS_LEN

    # If stdout isn't a TTY (redirected), print normally.
    if not sys.stdout.isatty():
        sys.stdout.write(line + "\n")
        sys.stdout.flush()
        return

    cols = shutil.get_terminal_size((80, 20)).columns
    if cols < 20:
        cols = 20
    max_len = max(0, cols - 1)  # avoid wrap at the last column

    # Sanitize + truncate to avoid wrap.
    line = line.replace("\n", " ").replace("\r", " ")
    if max_len and len(line) > max_len:
        line = (line[: max_len - 1] + "…") if max_len > 1 else ""

    # Clear leftovers from a previously longer line.
    if len(line) < _LAST_STATUS_LEN:
        line = line + (" " * (_LAST_STATUS_LEN - len(line)))
    _LAST_STATUS_LEN = len(line)

    sys.stdout.write("\r" + line + "\033[0K")  # clear to end of line
    sys.stdout.flush()


def print_controls():
    print()
    print("Controls:")
    print("  PID tuning: P=next PID, 1/2/3=select Kp/Ki/Kd, +/- adjust, U=send one, Z=send all")

    print("  Space : ARM/DISARM toggle (forces THR=0 when arming)")
    print("  W/S   : throttle + / -")
    print("  J/L   : roll  - / +")
    print("  I/K   : pitch + / -")
    print("  A/D   : yaw   - / +")
    print("  X     : throttle = 0")
    print("  C     : center roll/pitch/yaw = 0")
    print("  Q     : quit (sends DISARM burst)")
    print()


async def find_device_address(timeout: float = 6.0) -> Optional[str]:
    """
    Compatible scanner:
    - Prefer exact device name match.
    - If not found, list all devices so you can copy/paste address.
    """
    print(f"Scanning for {DEVICE_NAME} (timeout {timeout:.0f}s)...")
    devices = await BleakScanner.discover(timeout=timeout)

    # 1) Match by name (most reliable across Bleak versions)
    for d in devices:
        if (d.name or "").strip() == DEVICE_NAME:
            print(f"FOUND by name: {d.address}  name={d.name!r}")
            return d.address

    # 2) Not found -> show what was seen
    print("Not found by name. Devices seen:")
    for d in devices:
        print(f"  {d.address}  name={d.name!r}")

    return None


async def ensure_services(client: BleakClient):
    """
    Prevents: 'Service Discovery has not been performed yet'
    by forcing discovery before the first write.
    """
    try:
        await client.get_services()
    except Exception as e:
        print("WARNING: get_services() failed:", e)

    # Optional: verify characteristic exists
    try:
        if client.services and client.services.get_characteristic(CHAR_UUID) is None:
            print("WARNING: characteristic not found after discovery.")
            print("         Check CHAR_UUID / SERVICE_UUID in Arduino code.")
    except Exception:
        pass

def make_pid_packet(pid_id: int, kp: float, ki: float, kd: float) -> bytes:
    """
    16-byte PID packet:
      [0]=0xB1 [1]=pid_id [2..13]=kp,ki,kd float32 LE [14]=xorCRC(0..13) [15]=0xB2
    pid_id mapping:
      0 ang_roll, 1 ang_pitch, 2 yaw_heading, 3 rate_roll, 4 rate_pitch, 5 rate_yaw
    """
    base = struct.pack("<BBfff", 0xB1, pid_id & 0xFF, float(kp), float(ki), float(kd))  # 14 bytes
    crc = 0
    for b in base:
        crc ^= b
    return base + bytes([crc & 0xFF, 0xB2])


async def write_pid_packet(client, pkt: bytes):
    await client.write_gatt_char(PID_UUID, pkt, response=WRITE_WITH_RESPONSE)
async def write_packet(client: BleakClient, pkt: bytearray):
    await client.write_gatt_char(CHAR_UUID, pkt, response=WRITE_WITH_RESPONSE)


async def disarm_burst(client: BleakClient, bursts: int = 12, delay_s: float = 0.02):
    """Send several disarm packets so ESP32 definitely receives it."""
    pkt = make_packet(0, 0, 0, 0, False)
    for _ in range(bursts):
        try:
            await write_packet(client, pkt)
        except Exception:
            break
        await asyncio.sleep(delay_s)


async def main():
    address = await find_device_address(timeout=6.0)
    if not address:
        print("ERROR: device not found. If you see it in the list, copy its address and hardcode it.")
        return

    print("Connecting...")
    client = BleakClient(address, timeout=10.0)

    try:
        await client.connect()
        if not client.is_connected:
            print("ERROR: could not connect.")
            return

        await ensure_services(client)

        telem_latest = Telemetry()

        def _telem_cb(_sender: int, data: bytearray):
            nonlocal telem_latest
            t = parse_telem(bytes(data))
            if t is not None:
                telem_latest = t

        
        DEBUG_PRINT = False  # set True to print BLE debug text lines

        # BLE debug line reassembly (20-byte framed notifications)
        # Frame format: [0]=0xD1 [1]=msg_id [2]=chunk_idx [3]=total_chunks [4..]=payload (padded with 0x00)
        dbg_parts = {}  # msg_id -> {"total": int, "chunks": {idx: bytes}}

        def _dbg_cb(_sender: int, data: bytearray):
            if not data or len(data) < 4:
                return
            if data[0] != 0xD1:
                return
            msg_id = data[1]
            idx = data[2]
            total = data[3]
            payload = bytes(data[4:])

            entry = dbg_parts.setdefault(msg_id, {"total": total, "chunks": {}})
            entry["total"] = total
            entry["chunks"][idx] = payload

            if len(entry["chunks"]) >= entry["total"]:
                assembled = b"".join(entry["chunks"].get(i, b"") for i in range(entry["total"]))
                line = assembled.rstrip(b"\x00").decode("utf-8", errors="replace")
                if DEBUG_PRINT:
                    sys.stdout.write("\r\033[2K")
                    sys.stdout.flush()
                    print(line)
                dbg_parts.pop(msg_id, None)


        # Subscribe to telemetry notifications (safe if characteristic not present)
        try:
            await client.start_notify(TELEM_UUID, _telem_cb)
        except Exception as e:
            print("WARNING: telemetry notify not started:", e)

        print(f"Connected. Sending packets at {SEND_HZ:.0f} Hz "
              f"(response={'ON' if WRITE_WITH_RESPONSE else 'OFF'}).")
        print_controls()

        state = Sticks()
        thr_step = 5
        stick_step = 5


        # PID tuning slots (keep these in sync with Arduino defaults if you change them)
        pid_names = ["ang_roll", "ang_pitch", "yaw_heading", "rate_roll", "rate_pitch", "rate_yaw"]
        pid_vals = [
            [3.0, 0.0, 0.06],      # ang_roll
            [3.0, 0.0, 0.06],      # ang_pitch
            [2.0, 0.0, 0.0],       # yaw_heading
            [0.08, 0.02, 0.0015],  # rate_roll
            [0.08, 0.02, 0.0015],  # rate_pitch
            [0.12, 0.00, 0.0],     # rate_yaw
        ]
        pid_idx = 0
        term_idx = 0  # 0=Kp 1=Ki 2=Kd
        term_names = ["Kp", "Ki", "Kd"]

        def pid_step(idx: int, term: int) -> float:
            # bigger steps for angle loop, smaller for rate loop
            if idx <= 2:
                return [0.10, 0.01, 0.01][term]
            else:
                return [0.005, 0.001, 0.0005][term]


        last_ui = 0.0
        next_send = time.monotonic()

        with RawKeyboard() as kb:
            while True:
                # ---- key handling ----
                ch = kb.read_char_nonblocking()
                if ch:
                    c = ch.lower()

                    if c == "q":
                        print("\nQuit -> DISARM burst.")
                        state.armed = False
                        state.thr = 0
                        await disarm_burst(client)
                        try:
                            await client.stop_notify(TELEM_UUID)
                        except Exception:
                            pass
                        break

                    if c == " ":
                        if not state.armed:
                            state.thr = 0
                            state.armed = True
                        else:
                            state.armed = False
                            state.thr = 0

                    elif c == "w":
                        state.thr = min(255, state.thr + thr_step)
                    elif c == "s":
                        state.thr = max(0, state.thr - thr_step)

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

                    elif c == "x":
                        state.thr = 0
                    elif c == "c":
                        state.roll = state.pitch = state.yaw = 0


                    # ---- PID tuning keys (only safe when DISARMED) ----
                    elif c == "p":
                        pid_idx = (pid_idx + 1) % len(pid_names)
                        print(f"\nPID select: {pid_idx}={pid_names[pid_idx]}  "
                              f"{term_names[term_idx]}={pid_vals[pid_idx][term_idx]:.6f}")
                    elif c in ("1", "2", "3"):
                        term_idx = int(c) - 1
                        print(f"\nPID term: {term_names[term_idx]}  "
                              f"{pid_names[pid_idx]}={pid_vals[pid_idx][term_idx]:.6f}")
                    elif c in ("+", "="):
                        step = pid_step(pid_idx, term_idx)
                        pid_vals[pid_idx][term_idx] = max(0.0, pid_vals[pid_idx][term_idx] + step)
                        print(f"\nPID {pid_names[pid_idx]} {term_names[term_idx]} -> {pid_vals[pid_idx][term_idx]:.6f}")
                    elif c == "-":
                        step = pid_step(pid_idx, term_idx)
                        pid_vals[pid_idx][term_idx] = max(0.0, pid_vals[pid_idx][term_idx] - step)
                        print(f"\nPID {pid_names[pid_idx]} {term_names[term_idx]} -> {pid_vals[pid_idx][term_idx]:.6f}")
                    
                    elif c == "z":
                        if state.armed or state.thr != 0:
                            print("\nRefusing PID send while ARMED or throttle>0. Disarm and set THR=0.")
                        else:
                            try:
                                for i, (kp, ki, kd) in enumerate(pid_vals):
                                    pkt_pid = make_pid_packet(i, kp, ki, kd)
                                    await write_pid_packet(client, pkt_pid)
                                    await asyncio.sleep(0.03)
                                print("\nSent ALL PID sets (0..5).")
                            except Exception as e:
                                print("\nPID write failed:", e)
                    elif c == "u":
                        if state.armed or state.thr != 0:
                            print("\nRefusing PID send while ARMED or throttle>0. Disarm and set THR=0.")
                        else:
                            kp, ki, kd = pid_vals[pid_idx]
                            pkt_pid = make_pid_packet(pid_idx, kp, ki, kd)
                            try:
                                await write_pid_packet(client, pkt_pid)
                                print(f"\nSent PID {pid_idx}={pid_names[pid_idx]} kp={kp:.6f} ki={ki:.6f} kd={kd:.6f}")
                            except Exception as e:
                                print("\nPID write failed:", e)


                # ---- fixed send rate ----
                now = time.monotonic()
                if now < next_send:
                    await asyncio.sleep(min(0.005, next_send - now))
                    continue
                next_send += DT

                pkt = make_packet(state.thr, state.roll, state.pitch, state.yaw, state.armed)

                try:
                    await write_packet(client, pkt)
                except Exception as e:
                    print("\nWrite failed:", e)
                    # Best effort disarm
                    try:
                        await disarm_burst(client, bursts=6, delay_s=0.01)
                    except Exception:
                        pass
                    break

                # ---- UI print (one-line) ----
                wall = time.time()
                if wall - last_ui > 0.1:
                    last_ui = wall
                    tl = telem_latest
                    cols = shutil.get_terminal_size((80, 20)).columns if sys.stdout.isatty() else 80
                    line = (
                        f"TX t={state.thr:3d} r={state.roll:+4d} p={state.pitch:+4d} y={state.yaw:+4d} a={int(state.armed)}"
                        f" | RX t={tl.thr:3d} a={int(tl.armed)} l={int(tl.link_ok)}"
                        f" ang=({tl.roll_deg:+5.1f},{tl.pitch_deg:+5.1f})"
                    )
                    if cols >= 95:
                        line += f" gz={tl.gz_dps:+5.1f}"
                    if cols >= 125:
                        line += f" m=({tl.m1:4d},{tl.m2:4d},{tl.m3:4d},{tl.m4:4d})"
                    print_status(line)

    finally:
        if client.is_connected:
            try:
                await disarm_burst(client, bursts=6, delay_s=0.01)
            except Exception:
                pass
            await client.disconnect()
        print()
        print("Disconnected.")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nCtrl+C. Exiting.")
