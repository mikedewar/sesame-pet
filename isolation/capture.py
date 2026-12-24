#!/usr/bin/env python3
"""Reset the ESP32 via DTR/RTS and dump serial for CAPTURE seconds to stdout.

Env:  PORT (default /dev/ttyACM0), BAUD (115200), CAPTURE (seconds, int).
"""
import os
import sys
import time

import serial

PORT = os.environ.get("PORT", "/dev/ttyACM0")
BAUD = int(os.environ.get("BAUD", "115200"))
CAP = int(os.environ.get("CAPTURE", "10"))


def main():
    s = serial.Serial(PORT, BAUD, timeout=0.2)
    # DTR/RTS reset dance: hold EN low briefly to force a clean boot.
    s.setDTR(False)
    s.setRTS(True)
    time.sleep(0.1)
    s.setRTS(False)
    time.sleep(0.1)
    s.reset_input_buffer()

    end = time.time() + CAP
    while time.time() < end:
        line = s.readline()
        if not line:
            continue
        sys.stdout.write(line.decode(errors="replace"))
        sys.stdout.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
