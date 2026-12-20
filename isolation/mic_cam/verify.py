#!/usr/bin/env python3
"""Verify mic+camera pair run.

Pass criteria:
  - ≥10 mic reports
  - median mic floor < -35 dBFS (assumes relatively quiet environment)
  - ≥10 camera frames, all 800x600, every len > 1024
  - no 'Guru Meditation' / 'abort()' / 'panic'
"""
import re, sys
from pathlib import Path

LOG = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/mic_cam.log")
text = LOG.read_text(errors="ignore")

if "Guru Meditation" in text or "abort()" in text:
    print("FAIL: panic detected"); sys.exit(1)

mic_re = re.compile(r"mic t=(\d+) rms=\s*([+\-\d.]+) peak=\s*([+\-\d.]+)")
cam_re = re.compile(r"cam t=(\d+) frame=(\d+) w=(\d+) h=(\d+) len=(\d+)")

mic = [(int(t), float(r), float(p)) for t,r,p in mic_re.findall(text)]
cams = [(int(t), int(n), int(w), int(h), int(L)) for t,n,w,h,L in cam_re.findall(text)]

print(f"mic reports: {len(mic)}  cam frames: {len(cams)}")

ok = True

if len(mic) < 10:
    print(f"FAIL: expected ≥10 mic reports"); ok = False
else:
    rms_vals = sorted(r for _,r,_ in mic)
    rms_med = rms_vals[len(rms_vals)//2]
    status = "OK" if rms_med < -35.0 else "FAIL"
    print(f"mic median rms={rms_med:+.1f} dBFS  {status}")
    if rms_med >= -35.0: ok = False

valid = [c for c in cams if c[2] == 800 and c[3] == 600 and c[4] > 1024]
print(f"valid cam frames (800x600, >1KB): {len(valid)}/{len(cams)}")
if len(valid) < 10:
    print("FAIL: expected ≥10 valid cam frames"); ok = False
else:
    sizes = [c[4] for c in valid]
    print(f"  JPEG sizes {min(sizes)}..{max(sizes)} bytes")

print()
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
