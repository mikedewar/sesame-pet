#!/usr/bin/env bash
# Pyserial-based line-buffered tail into the live log. Doesn't poke DTR.
exec python3 - "$@" <<'PY'
import serial, sys, os, time
LOG = os.path.expanduser("~/sesame-pet/isolation/logs/wake_doa.live.log")
s = serial.Serial("/dev/ttyACM0", 115200, timeout=0.5)
with open(LOG, "ab", buffering=0) as f:
    while True:
        line = s.readline()
        if line:
            f.write(line)
PY
