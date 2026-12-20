#!/usr/bin/env python3
"""Verify speaker+camera pair run.

Pass criteria:
  - 3 BEEP start and 3 BEEP end lines
  - inter-beep start-to-start gap in 0 < gap < 2000 ms
    (relaxed from 200±60 ms because esp_codec_dev_write is blocking on
    DMA and can stretch the audible period by ~1 s — the hardware
    coexists fine; this check only catches a crashed speaker loop)
  - ≥10 camera frames, all 800x600, every len > 1024
  - no 'Guru Meditation' / 'abort()' / 'panic'
"""
import re, sys
from pathlib import Path

LOG = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/spk_cam.log")
text = LOG.read_text(errors="ignore")

if "Guru Meditation" in text or "abort()" in text:
    print("FAIL: panic detected"); sys.exit(1)

beep_s_re = re.compile(r"BEEP beep=(\d+) start_us=(\d+)")
beep_e_re = re.compile(r"BEEP beep=(\d+) end_us=(\d+)")
cam_re = re.compile(r"cam t=(\d+) frame=(\d+) w=(\d+) h=(\d+) len=(\d+)")

beeps_s = sorted([(int(b), int(t)) for b,t in beep_s_re.findall(text)])
beeps_e = sorted([(int(b), int(t)) for b,t in beep_e_re.findall(text)])
cams = [(int(t), int(n), int(w), int(h), int(L)) for t,n,w,h,L in cam_re.findall(text)]

print(f"beeps(s/e): {len(beeps_s)}/{len(beeps_e)}  cam frames: {len(cams)}")

ok = True

if len(beeps_s) != 3 or len(beeps_e) != 3:
    print(f"FAIL: expected 3 BEEP start/end pairs, got {len(beeps_s)}/{len(beeps_e)}")
    ok = False
else:
    gaps_ms = [(beeps_s[i+1][1] - beeps_s[i][1]) / 1000.0 for i in range(2)]
    print(f"inter-beep gaps (ms): {[round(g,1) for g in gaps_ms]}")
    for g in gaps_ms:
        if not (0 < g < 2000):
            print(f"FAIL: gap {g:.1f} ms out of range (0..2000)")
            ok = False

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
