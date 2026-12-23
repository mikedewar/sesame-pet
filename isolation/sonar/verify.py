#!/usr/bin/env python3
"""US-100 sonar — pass if:
  - no boot panic
  - at least 30 pings returned a plausible distance (20..4500 mm)
  - no driver errors
  - timeouts under 10

Firmware pings forever; harness captures a fixed window of serial.
"""
import re
import sys
from pathlib import Path

log = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/sonar.log").read_text(errors="ignore")

if "Guru Meditation" in log or "abort()" in log:
    print("FAIL: panic/abort in log")
    sys.exit(1)

good_mm   = [int(m) for m in re.findall(r"SONAR seq=\d+ mm=(\d+)\b", log)]
timeouts  = len(re.findall(r"mm=TIMEOUT",      log))
oors      = len(re.findall(r"mm=OUT_OF_RANGE", log))
shorts    = len(re.findall(r"mm=SHORT",        log))
drvers    = len(re.findall(r"mm=DRIVER_ERR",   log))

plausible = [v for v in good_mm if 20 <= v <= 4500]

ok = True
if drvers > 0:
    print(f"FAIL: driver errors={drvers}")
    ok = False
if timeouts >= 10:
    print(f"FAIL: too many timeouts={timeouts}")
    ok = False
if len(plausible) < 30:
    print(f"FAIL: plausible reads={len(plausible)} (<30)")
    ok = False

if plausible:
    lo, hi = min(plausible), max(plausible)
    mean = sum(plausible) / len(plausible)
    print(f"plausible={len(plausible)} range={lo}..{hi}mm mean={mean:.0f}mm "
          f"timeouts={timeouts} oor={oors} short={shorts} drvers={drvers}")
else:
    print(f"plausible=0 timeouts={timeouts} oor={oors} short={shorts} drvers={drvers}")

sys.exit(0 if ok else 1)
