#!/usr/bin/env python3
"""
AT6010 Radar Module Serial Debug Tool

Connects to the MS60-3015S80M4 radar module (AT6010 SOC) via UART
for interactive debugging, command sending, and auto-report monitoring.

Default baud: 921600, 8N1

Usage:
    python radar_debug.py [--port COM3] [--baud 921600]
"""

import argparse
import struct
import sys
import time
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Optional

import serial
import serial.tools.list_ports

# ─── Protocol Constants ──────────────────────────────────────────────

HEAD_AUTO_REPORT = 0x5A  # Auto-report frame from radar
HEAD_CMD = 0x58          # Command frame to radar
HEAD_RESP = 0x59         # Response frame from radar
MAX_PAYLOAD = 64

# Auto-report types
REPORT_NAMES = {
    0: "Full Detection (fmcw_det_info_t)",
    1: "Height (htm_det_info_t)",
    2: "Presence (pod_det_info_t)",
    3: "Motion Presence (mot_det_info_t)",
    4: "Breathing/Heart Rate (bhr_det_info_t)",
    5: "Region Detection (rgn_det_info_t)",
    6: "Short Breathing/Heart Rate",
    7: "BSD Detection (bsd_det_info_t)",
}

# Detection result flags
DET_RESULT_NAMES = {
    0x01: "Approaching", 0x02: "Leaving",
    0x04: "Moving", 0x08: "Micro-motion", 0x10: "Breathing",
}

# ─── Data Types ──────────────────────────────────────────────────────


@dataclass
class BsdObject:
    range_m: int       # meters
    angle_deg: int     # degrees, positive=right
    velocity_ms: int   # m/s
    obj_id: int

    def __str__(self):
        direction = "→" if self.angle_deg > 0 else "←"
        return (f"  #{self.obj_id}: {self.range_m:>4d}m "
                f"{direction} {abs(self.angle_deg):>3d}°  "
                f"{self.velocity_ms:>4d}m/s")


@dataclass
class BsdDetection:
    objects: list[BsdObject] = field(default_factory=list)

    def __str__(self):
        if not self.objects:
            return "  (no objects)"
        return "\n".join(str(o) for o in self.objects)


@dataclass
class FullDetection:
    is_detected: int
    det_result: int
    range_mm: int
    angle_deg: int
    velocity_ms: int
    range_conf: int
    angle_conf: int
    frame_idx: int

    def __str__(self):
        if not self.is_detected:
            return "  No detection"
        result_str = "|".join(
            name for flag, name in DET_RESULT_NAMES.items()
            if self.det_result & flag
        ) or f"0x{self.det_result:02X}"
        return (f"  {result_str} | range={self.range_mm}mm "
                f"({self.range_mm/1000:.1f}m) | angle={self.angle_deg}° "
                f"| r_conf={self.range_conf} a_conf={self.angle_conf}")


@dataclass
class MotionPresence:
    is_detected: int
    det_result: int
    range_mm: int
    angle_deg: int
    velocity_ms: int

    def __str__(self):
        if not self.is_detected:
            return "  No motion"
        result_str = "|".join(
            name for flag, name in DET_RESULT_NAMES.items()
            if self.det_result & flag
        )
        return (f"  {result_str} | {self.range_mm}mm "
                f"({self.range_mm/1000:.1f}m) | {self.angle_deg}°")


@dataclass
class RawFrame:
    head: int
    length: int
    typ: int
    payload: bytes

# ─── Frame Parser ────────────────────────────────────────────────────


class FrameParser:
    """State machine parser for AT6010 serial frames."""

    def __init__(self):
        self._buf = bytearray()
        self._state = "WAIT_HEAD"

    def feed(self, byte: int) -> Optional[RawFrame]:
        if self._state == "WAIT_HEAD":
            if byte in (HEAD_AUTO_REPORT, HEAD_RESP):
                self._state = "WAIT_LEN"
                self._buf = bytearray([byte])
            # Ignore 0x58 (commands) in the receiver
        elif self._state == "WAIT_LEN":
            length = byte
            if 1 <= length <= MAX_PAYLOAD:
                self._state = "WAIT_TYPE"
                self._buf.append(byte)
            else:
                self._state = "WAIT_HEAD"
        elif self._state == "WAIT_TYPE":
            self._state = "WAIT_PAYLOAD"
            self._buf.append(byte)
        elif self._state == "WAIT_PAYLOAD":
            self._buf.append(byte)
            # PAYLOAD bytes = length - 1 (TYPE already counted in length)
            payload_count = len(self._buf) - 3  # head, len, type
            expected_payload = self._buf[1] - 1
            if payload_count >= expected_payload:
                self._state = "WAIT_CHECK"
        elif self._state == "WAIT_CHECK":
            self._buf.append(byte)
            self._state = "WAIT_HEAD"
            if self._validate_checksum():
                return self._make_frame()
        return None

    def reset(self):
        self._state = "WAIT_HEAD"
        self._buf = bytearray()

    def _validate_checksum(self) -> bool:
        expected = sum(self._buf[:-1]) & 0xFF
        return expected == self._buf[-1]

    def _make_frame(self) -> RawFrame:
        return RawFrame(
            head=self._buf[0],
            length=self._buf[1],
            typ=self._buf[2],
            payload=bytes(self._buf[3:-1]),
        )

# ─── Frame Decoders ──────────────────────────────────────────────────


def decode_bsd(payload: bytes) -> BsdDetection:
    """Decode BSD detection info (TYPE=7)."""
    if len(payload) < 4:
        return BsdDetection()
    obj_num = struct.unpack_from("<H", payload, 0)[0]
    obj_num = min(obj_num, 8)
    objects = []
    for i in range(obj_num):
        off = 4 + i * 4
        if off + 4 > len(payload):
            break
        r, a, v, oid = struct.unpack_from("bbbb", payload, off)
        objects.append(BsdObject(range_m=r, angle_deg=a, velocity_ms=v, obj_id=oid & 0xFF))
    return BsdDetection(objects=objects)


def decode_full_detection(payload: bytes) -> FullDetection:
    """Decode full detection info (TYPE=0)."""
    if len(payload) < 20:
        return FullDetection(0, 0, 0, 0, 0, 0, 0, 0)
    is_det, det_r, rng, ang, vel = struct.unpack_from("<BBhhi", payload, 0)
    # Bytes 8-14: reserved[6], then rb_conf, angle_conf, frame_idx
    rb_conf = payload[14] if len(payload) > 14 else 0
    ang_conf = payload[15] if len(payload) > 15 else 0
    frame_idx = struct.unpack_from("<I", payload, 16)[0] if len(payload) >= 20 else 0
    return FullDetection(is_det, det_r, rng, ang, vel, rb_conf, ang_conf, frame_idx)


def decode_motion_presence(payload: bytes) -> MotionPresence:
    """Decode motion presence detection (TYPE=3)."""
    if len(payload) < 10:
        return MotionPresence(0, 0, 0, 0, 0)
    is_det, det_r, rng, ang, vel = struct.unpack_from("<BBhhi", payload, 0)
    return MotionPresence(is_det, det_r, rng, ang, vel)

# ─── Command Builder ─────────────────────────────────────────────────


def build_command(cmd: int, params: bytes = b"") -> bytes:
    """Build a command frame (HEAD=0x58)."""
    data = bytearray()
    data.append(HEAD_CMD)
    data.append(cmd)
    data.append(len(params))
    data.extend(params)
    # Checksum: 16-bit little-endian sum of all preceding bytes.
    # (Protocol: Check Code = Head + Payload sum, transmitted lo then hi.
    #  A single byte is only correct for sums < 0x100 — `enable`, `version`
    #  and `set baud` all exceed that.)
    check = sum(data)
    data.append(check & 0xFF)
    data.append((check >> 8) & 0xFF)
    return bytes(data)


def parse_response(frame: RawFrame) -> str:
    """Parse a response frame (HEAD=0x59)."""
    cmd = frame.typ
    if frame.length > 1 and len(frame.payload) >= 1:
        status = frame.payload[0]
        status_str = "OK" if status == 0 else f"ERR({status})"
        data_hex = frame.payload[1:].hex(" ") if len(frame.payload) > 1 else ""
        return f"  CMD 0x{cmd:02X} → {status_str}  data: [{data_hex}]"
    return f"  CMD 0x{cmd:02X} → payload: {frame.payload.hex(' ')}"

# ─── Serial Handler ──────────────────────────────────────────────────


class RadarSerial:
    def __init__(self, port: str, baud: int = 921600):
        self.ser = serial.Serial(port, baud, timeout=0.5)
        self.parser = FrameParser()

    def close(self):
        self.ser.close()

    def send_command(self, cmd: int, params: bytes = b"") -> bytes:
        """Send command, wait for response, return response frame bytes."""
        frame = build_command(cmd, params)
        self.ser.write(frame)
        self.ser.flush()
        time.sleep(0.05)
        # Read response
        resp = self._read_frame(head=HEAD_RESP, timeout=2.0)
        return resp

    def _read_frame(self, head: int, timeout: float = 0.5) -> bytes:
        """Read until a frame with given head byte is found."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            raw = self.ser.read(1)
            if raw:
                frame = self.parser.feed(raw[0])
                if frame and frame.head == head:
                    return frame
            else:
                time.sleep(0.001)
        return b""

    def monitor(self, duration: float = 0, report_types: set = None):
        """
        Monitor auto-report frames indefinitely or for duration seconds.
        report_types: set of type IDs to display (None = all).
        """
        if report_types is None:
            report_types = {0, 3, 7}  # Default: Full, Motion, BSD

        start = time.time()
        bsd_count = 0
        other_count = 0
        frame_count = 0
        resp_count = 0

        print(f"\n{'='*60}")
        print(f"Monitoring auto-report frames (types: {sorted(report_types)})...")
        print(f"Press Ctrl+C to stop.\n")
        print(f"{'TIME':>10s} {'TYPE':>6s} {'NAME':<35s} DATA")
        print(f"{'-'*10} {'-'*6} {'-'*35} {'-'*20}")

        try:
            while True:
                raw = self.ser.read(1)
                if not raw:
                    if duration and time.time() - start > duration:
                        break
                    continue

                frame = self.parser.feed(raw[0])
                if frame is None:
                    continue

                elapsed = time.time() - start if start else 0
                frame_count += 1

                if frame.head == HEAD_RESP:
                    resp_count += 1
                    print(f"{elapsed:>9.3f}s {'RESP':>6s} {'Command Response':<35s} "
                          f"{parse_response(frame)}")

                elif frame.head == HEAD_AUTO_REPORT:
                    if frame.typ not in report_types:
                        continue

                    name = REPORT_NAMES.get(frame.typ, f"Unknown-{frame.typ}")
                    data_str = ""

                    if frame.typ == 7:
                        det = decode_bsd(frame.payload)
                        data_str = f"\n{det}"
                        bsd_count += 1
                    elif frame.typ == 0:
                        det = decode_full_detection(frame.payload)
                        data_str = f"\n{det}"
                    elif frame.typ == 3:
                        det = decode_motion_presence(frame.payload)
                        data_str = f"\n{det}"
                    else:
                        data_str = frame.payload.hex(" ")
                        other_count += 1

                    print(f"{elapsed:>9.3f}s {frame.typ:>6d} {name:<35s} {data_str}")

        except KeyboardInterrupt:
            print(f"\n{'='*60}")
            print(f"Stopped. Frames: {frame_count} total, {bsd_count} BSD, "
                  f"{other_count} other, {resp_count} responses")
            print(f"{'='*60}")

# ─── Command Actions ─────────────────────────────────────────────────


def cmd_enable_radar(radar: RadarSerial, enable: bool = True):
    """Enable or disable radar sensing."""
    val = 0x01 if enable else 0x00
    resp = radar.send_command(0xD1, bytes([val]))
    status = "ON" if enable else "OFF"
    print(f"Radar {status}: ", end="")
    print_result(resp)


def cmd_get_state(radar: RadarSerial):
    """Get radar sensing state."""
    resp = radar.send_command(0xD0)
    if resp and len(resp.payload) >= 1:
        state = "ON" if resp.payload[0] else "OFF"
        print(f"Radar state: {state}")
    else:
        print("No response")


def cmd_get_version(radar: RadarSerial):
    """Get software/hardware version."""
    resp = radar.send_command(0xFE)
    if resp and len(resp.payload) >= 8:
        sw_major, sw_minor, sw_rev, cust_major, cust_minor, hw_major, hw_minor, _ = \
            struct.unpack_from("<BBBBBBBB", resp.payload, 0)
        print(f"SDK version:    v{sw_major}.{sw_minor}.{sw_rev}")
        print(f"Custom version: v{cust_major}.{cust_minor}")
        print(f"Hardware:       v{hw_major}.{hw_minor}")
    else:
        print("No response or invalid data")


def cmd_get_detection(radar: RadarSerial):
    """Get radar detection info (TYPE=0, command mode)."""
    resp = radar.send_command(0x30)
    if resp and len(resp.payload) >= 14:
        det = decode_full_detection(resp.payload)
        print(f"Detection info:")
        print(det)
    else:
        print("No response")


def cmd_set_baud(radar: RadarSerial, new_baud: int):
    """Switch radar baud rate. NOTE: requires reconnection at new baud."""
    params = struct.pack("<I", new_baud)
    resp = radar.send_command(0x19, params)
    if resp and len(resp.payload) >= 1:
        if resp.payload[0] == 0:
            print(f"Baud rate switch to {new_baud} OK. "
                  f"Reconnect at new baud rate to continue.")
        else:
            print(f"Baud rate switch failed")


def print_result(resp):
    """Print command response result."""
    if resp and len(resp.payload) >= 1:
        ok = resp.payload[0] == 0
        print("OK" if ok else f"Error (code {resp.payload[0]})")
        if len(resp.payload) > 1:
            print(f"  Data: {resp.payload[1:].hex(' ')}")
    else:
        print("No response (timeout)")

# ─── Interactive Shell ───────────────────────────────────────────────


HELP_TEXT = """
Commands:
  mon [types]    - Monitor auto-report frames (default: types 0,3,7)
                   e.g.: mon 7        (BSD only)
                   e.g.: mon 0,3,7,5  (multiple types)
  stop           - Stop monitoring
  enable         - Enable radar sensing
  disable        - Disable radar sensing
  state          - Get radar state (on/off)
  detect         - Get detection info (command mode, type 0)
  version        - Get software/hardware version
  baud <rate>    - Switch baud rate (WARNING: requires reconnect)
  raw <hex>      - Send raw hex bytes, wait for response
                   e.g.: raw 58D0002801
  help           - Show this help
  quit/exit      - Exit
"""


def interactive(port: str, baud: int):
    radar = RadarSerial(port, baud)
    print(f"\nConnected to {port} at {baud} baud")
    print(f"AT6010 Radar Debug Tool — type 'help' for commands\n")

    monitoring = False

    try:
        while True:
            try:
                line = input("radar> ").strip()
            except (KeyboardInterrupt, EOFError):
                print()
                break

            if not line:
                continue

            parts = line.split()
            cmd = parts[0].lower()

            if cmd == "help":
                print(HELP_TEXT)

            elif cmd == "enable":
                cmd_enable_radar(radar, True)

            elif cmd == "disable":
                cmd_enable_radar(radar, False)

            elif cmd == "state":
                cmd_get_state(radar)

            elif cmd == "detect":
                cmd_get_detection(radar)

            elif cmd == "version":
                cmd_get_version(radar)

            elif cmd == "baud":
                if len(parts) < 2:
                    print("Usage: baud <rate>  (e.g., baud 115200)")
                    continue
                new_baud = int(parts[1])
                cmd_set_baud(radar, new_baud)

            elif cmd == "mon":
                types = {0, 3, 7}  # default
                if len(parts) > 1:
                    types = {int(t.strip()) for t in parts[1].split(",")}
                radar.monitor(report_types=types)

            elif cmd == "raw":
                if len(parts) < 2:
                    print("Usage: raw <hex_bytes>")
                    continue
                data = bytes.fromhex(parts[1])
                cmd_byte = data[4] if len(data) > 4 else data[1]
                params = data[6:] if len(data) > 6 else b""
                if data[0] == HEAD_CMD and len(data) >= 5:
                    cmd_byte = data[1]
                    params = data[3:-2]  # strip head, cmd, len, checksum, pad
                resp = radar.send_command(cmd_byte, params)
                if resp and len(resp.payload) >= 1:
                    ok = resp.payload[0] == 0
                    print(f"Response: {'OK' if ok else f'Error {resp.payload[0]}'}")
                    if len(resp.payload) > 1:
                        print(f"  Data: {resp.payload[1:].hex(' ')}")
                else:
                    print("No response")

            elif cmd in ("quit", "exit"):
                break

            else:
                print(f"Unknown command: {cmd}. Type 'help' for commands.")

    finally:
        radar.close()
        print("Disconnected.")

# ─── Main ────────────────────────────────────────────────────────────


def list_ports():
    ports = serial.tools.list_ports.comports()
    if not ports:
        return
    print("Available serial ports:")
    for p in ports:
        print(f"  {p.device} - {p.description}")


def main():
    parser = argparse.ArgumentParser(
        description="AT6010 Radar Module Serial Debug Tool",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python radar_debug.py                    # auto-detect port, interactive
  python radar_debug.py -p COM3 -b 921600  # specify port and baud
  python radar_debug.py --monitor-only     # just dump BSD frames
  python radar_debug.py --init             # enable radar, show version
""",
    )
    parser.add_argument("-p", "--port", help="Serial port (e.g., COM3, /dev/ttyUSB0)")
    parser.add_argument("-b", "--baud", type=int, default=921600, help="Baud rate (default: 921600)")
    parser.add_argument("-m", "--monitor-only", action="store_true",
                        help="Just monitor auto-report frames (non-interactive)")
    parser.add_argument("-t", "--types", default="0,3,7",
                        help="Report types to show when monitoring (default: 0,3,7)")
    parser.add_argument("--init", action="store_true",
                        help="Enable radar and show version, then exit")
    parser.add_argument("--list", action="store_true", help="List available serial ports")
    args = parser.parse_args()

    if args.list:
        list_ports()
        return

    port = args.port
    if not port:
        ports = serial.tools.list_ports.comports()
        if not ports:
            print("ERROR: No serial ports found. Specify with --port.", file=sys.stderr)
            sys.exit(1)
        port = ports[0].device
        print(f"Auto-selected port: {port}")

    if args.monitor_only:
        radar = RadarSerial(port, args.baud)
        try:
            types = {int(t.strip()) for t in args.types.split(",")}
            radar.monitor(report_types=types)
        except KeyboardInterrupt:
            pass
        finally:
            radar.close()
        return

    if args.init:
        radar = RadarSerial(port, args.baud)
        try:
            print("Enabling radar...")
            cmd_enable_radar(radar, True)
            time.sleep(0.2)
            cmd_get_version(radar)
            time.sleep(0.1)
            cmd_get_state(radar)
        finally:
            radar.close()
        return

    interactive(port, args.baud)


if __name__ == "__main__":
    main()
