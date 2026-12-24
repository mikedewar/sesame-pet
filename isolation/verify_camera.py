#!/usr/bin/env python3
"""Camera alone — pass if a JPEG dump arrived between the markers and
reconstructs to a valid JPEG magic (FF D8 FF).
"""
import os
import re
import sys

log = open(os.environ["SERIAL_LOG"]).read()
no_panic = "Guru Meditation" not in log and "abort()" not in log

m = re.search(r"===JPEG_BEGIN len=(\d+)===\s*(.*?)\s*===JPEG_END===", log, re.S)
if not m:
    print(f"no JPEG markers found  no_panic={no_panic}  FAIL")
    sys.exit(1)

declared = int(m.group(1))
hexblob = re.sub(r"[^0-9a-fA-F]", "", m.group(2))
try:
    data = bytes.fromhex(hexblob)
except ValueError as e:
    print(f"bad hex ({e})  FAIL")
    sys.exit(1)

magic_ok = data[:3] == b"\xff\xd8\xff"
tail_ok  = data[-2:] == b"\xff\xd9"
size_ok  = abs(len(data) - declared) <= 2  # tolerate trailing newline bytes

print(f"declared={declared}  got={len(data)}  magic={magic_ok}  tail={tail_ok}  no_panic={no_panic}")
sys.exit(0 if (magic_ok and tail_ok and size_ok and no_panic) else 1)
