#!/usr/bin/env bash
# Live sonar readings. Resets the board first so the ping loop restarts
# cleanly, then shows one big centered distance line that updates in
# place. Ctrl-C to quit.
#
# Usage:  ./watch.sh [--raw]
#   --raw   stream every SONAR line as it arrives (no screen clearing)
#
# Port override: PORT=/dev/ttyACM1 ./watch.sh
set -eu
PORT="${PORT:-/dev/ttyACM0}"

if [ "${1:-}" = "--raw" ]; then
    MODE=raw
else
    MODE=pretty
fi

python3 - "$PORT" "$MODE" <<'PY'
import re, sys, time
import serial

port, mode = sys.argv[1], sys.argv[2]

s = serial.Serial(port, 115200, timeout=0.2)
# DTR/RTS reset so a stale, already-exited run restarts. On this board
# the native USB-serial-JTAG endpoint doesn't honour DTR/RTS the way an
# FTDI does, so this is only a hint — if you ever need a hard reset,
# press the PWR button.
s.setDTR(False); s.setRTS(True); time.sleep(0.1)
s.setRTS(False); time.sleep(0.1)
s.reset_input_buffer()

pat = re.compile(r"mm=(\d+)")
tmo = re.compile(r"mm=TIMEOUT")
first = True
last_mm = None
seen = 0

try:
    while True:
        raw = s.readline()
        if not raw:
            continue
        line = raw.decode(errors="replace").rstrip()
        if "SONAR" not in line:
            continue

        if mode == "raw":
            print(line, flush=True)
            continue

        if tmo.search(line):
            label = "   --- mm  (no echo)   "
        else:
            m = pat.search(line)
            if not m:
                continue
            mm = int(m.group(1))
            seen += 1
            label = f"  {mm:>5} mm   ({mm/10:>5.1f} cm)  "

        # Big readable single-line display. Clears to end-of-line so a
        # shorter value doesn't leave stale digits behind.
        sys.stdout.write("\r\033[2K  " + label + f"   [n={seen}]")
        sys.stdout.flush()
except KeyboardInterrupt:
    print()
    sys.exit(0)
PY
