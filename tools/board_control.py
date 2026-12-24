#!/usr/bin/env python3
"""Host-side control for the Sesame ESP32-S3 diagnostic interface.

Selects the board by USB VID:PID (default 303a:1001 — Espressif native
USB-serial/JTAG) so a second tty on the Pi can't be flashed by mistake.

Features:
  • `find`    — print the matched device path
  • `reset`   — touch-free reboot via esptool
  • `send`    — one-shot JSON request/response round-trip
  • `shell`   — interactive loop for poking the firmware

Usage:
    tools/board_control.py find
    tools/board_control.py reset
    tools/board_control.py send status
    tools/board_control.py send audio.mic_test --args '{"secs":1}'
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from typing import Optional

import serial  # pyserial
from serial.tools import list_ports

DEFAULT_VID_PID = os.environ.get("SESAME_VID_PID", "303a:1001")
DEFAULT_BAUD = int(os.environ.get("SESAME_BAUD", "115200"))
DEFAULT_TIMEOUT = float(os.environ.get("SESAME_TIMEOUT", "5.0"))


def find_port(vid_pid: str = DEFAULT_VID_PID) -> Optional[str]:
    """Return the device path for the first port matching vid:pid."""
    try:
        want_vid, want_pid = (int(x, 16) for x in vid_pid.lower().split(":"))
    except Exception:
        return None
    for p in list_ports.comports():
        if p.vid == want_vid and p.pid == want_pid:
            return p.device
    return None


def require_port(explicit: Optional[str] = None) -> str:
    port = explicit or os.environ.get("SESAME_SERIAL_PORT") or find_port()
    if not port or not os.path.exists(port):
        sys.stderr.write(
            f"board not found (vid:pid={DEFAULT_VID_PID}, "
            f"env SESAME_SERIAL_PORT={os.environ.get('SESAME_SERIAL_PORT')})\n"
        )
        sys.exit(2)
    return port


def esptool_reset(port: str) -> int:
    """Hard-reset the board without touching the soft-latch PWR button."""
    return subprocess.call([
        "esptool.py",
        "--chip", "esp32s3",
        "--port", port,
        "--before", "default_reset",
        "--after", "hard_reset",
        "run",
    ])


def _send_line(ser: serial.Serial, payload: dict) -> None:
    line = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
    ser.write(line)
    ser.flush()


def _read_reply(ser: serial.Serial, cmd: str, timeout: float) -> dict:
    """Read lines until one parses as a JSON object naming `cmd` in `test`."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        try:
            text = raw.decode("utf-8", errors="replace").strip()
        except Exception:
            continue
        if not text.startswith("{"):
            continue
        try:
            obj = json.loads(text)
        except Exception:
            continue
        if isinstance(obj, dict) and obj.get("test") == cmd:
            return obj
    raise TimeoutError(f"no reply for {cmd!r} within {timeout}s")


def send_command(port: str, cmd: str, args: Optional[dict] = None,
                 timeout: float = DEFAULT_TIMEOUT) -> dict:
    """One-shot: open, send, wait for matching reply, close."""
    payload: dict = {"command": cmd}
    if args is not None:
        payload["args"] = args
    with serial.Serial(port, DEFAULT_BAUD, timeout=0.5) as ser:
        ser.reset_input_buffer()
        _send_line(ser, payload)
        return _read_reply(ser, cmd, timeout)


def shell(port: str) -> int:
    """Simple interactive loop: lines of JSON in, JSON lines out."""
    print(f"[shell] connected to {port}; type a command name or JSON. Ctrl-D to quit.")
    try:
        while True:
            try:
                line = input("> ").strip()
            except EOFError:
                print()
                return 0
            if not line:
                continue
            if line.startswith("{"):
                try:
                    payload = json.loads(line)
                    cmd = payload.get("command")
                except Exception as e:
                    print(f"bad json: {e}")
                    continue
            else:
                cmd = line
                payload = {"command": cmd}
            if not cmd:
                print("missing 'command' key")
                continue
            try:
                with serial.Serial(port, DEFAULT_BAUD, timeout=0.5) as ser:
                    _send_line(ser, payload)
                    reply = _read_reply(ser, cmd, DEFAULT_TIMEOUT)
                print(json.dumps(reply, indent=2))
            except TimeoutError as e:
                print(f"timeout: {e}")
    except KeyboardInterrupt:
        print()
        return 0


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="override SESAME_SERIAL_PORT / auto VID:PID lookup")
    sub = ap.add_subparsers(dest="action", required=True)

    sub.add_parser("find", help="print detected board path")
    sub.add_parser("reset", help="hard-reset via esptool")

    p_send = sub.add_parser("send", help="one-shot request/response")
    p_send.add_argument("command")
    p_send.add_argument("--args", help="JSON object for args", default=None)
    p_send.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)

    sub.add_parser("shell", help="interactive request loop")

    args = ap.parse_args(argv)

    if args.action == "find":
        port = find_port()
        if port:
            print(port)
            return 0
        print("not found", file=sys.stderr)
        return 2

    port = require_port(args.port)

    if args.action == "reset":
        return esptool_reset(port)
    if args.action == "send":
        parsed_args = json.loads(args.args) if args.args else None
        try:
            reply = send_command(port, args.command, parsed_args, args.timeout)
        except TimeoutError as e:
            print(json.dumps({"error": "timeout", "detail": str(e)}))
            return 1
        print(json.dumps(reply, indent=2))
        return 0 if reply.get("status") == "PASS" else 1
    if args.action == "shell":
        return shell(port)
    return 2


if __name__ == "__main__":
    sys.exit(main())
