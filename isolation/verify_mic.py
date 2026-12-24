#!/usr/bin/env python3
"""Mic alone — pass if the room-floor RMS lines log sensibly:
  - at least 3 RMS reports captured
  - floor (median) below -35 dBFS (anything quieter than conversation)
  - no boot panic
"""
import os
import re
import statistics
import sys

log = open(os.environ["SERIAL_LOG"]).read()
pat = re.compile(r"rms=\s*([+-]?\d+\.\d+)")
vals = [float(m.group(1)) for m in pat.finditer(log)]
no_panic = "Guru Meditation" not in log and "abort()" not in log

if len(vals) < 3 or not no_panic:
    print(f"n_rms={len(vals)}  no_panic={no_panic}  FAIL")
    sys.exit(1)

med = statistics.median(vals)
print(f"n_rms={len(vals)}  median={med:+.1f} dBFS  no_panic={no_panic}")
sys.exit(0 if med < -35.0 else 1)
