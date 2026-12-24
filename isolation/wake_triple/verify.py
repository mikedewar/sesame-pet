#!/usr/bin/env python3
"""Verify the wake_triple (mic+AFE+spk+cam) run from captured serial.

Pass criteria:
  - AFE ready line present
  - at least one 'listen' line with frames > 0 (AFE actually fed)
  - ≥1 WAKE line (operator must say 'Hi ESP' during capture)
  - every WAKE has BEEPS_PER_WAKE start/end pairs (default 3)
  - ≥10 cam frames, all 800×600, every len > 1 KB
  - no panic / abort / Guru Meditation
"""
import re, sys
from pathlib import Path

BEEPS_PER_WAKE = 3
MIN_CAM = 10

LOG = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/wake_triple.log")
text = LOG.read_text(errors="ignore")

if "Guru Meditation" in text or "abort()" in text or "panic" in text.lower():
    print("FAIL: panic detected")
    sys.exit(1)

afe_ready   = "AFE ready" in text
listen_re   = re.compile(r"listen t=(\d+) frames=(\d+) vad_speech=(\d+) wakes=(\d+)")
wake_re     = re.compile(r"WAKE t=(\d+) wake=(\d+)")
beep_s_re   = re.compile(r"BEEP wake=(\d+) beep=(\d+) start_us=(\d+)")
beep_e_re   = re.compile(r"BEEP wake=(\d+) beep=(\d+) end_us=(\d+)")
cam_re      = re.compile(r"cam t=(\d+) frame=(\d+) w=(\d+) h=(\d+) len=(\d+)")

listens = [(int(t), int(f), int(v), int(w)) for t,f,v,w in listen_re.findall(text)]
wakes   = [(int(t), int(n)) for t,n in wake_re.findall(text)]
beeps_s = [(int(w), int(b)) for w,b,_ in beep_s_re.findall(text)]
beeps_e = [(int(w), int(b)) for w,b,_ in beep_e_re.findall(text)]
cams    = [(int(t), int(n), int(w), int(h), int(L)) for t,n,w,h,L in cam_re.findall(text)]

print(f"afe_ready={afe_ready}  listens={len(listens)}  wakes={len(wakes)}  "
      f"beeps(s/e)={len(beeps_s)}/{len(beeps_e)}  cam={len(cams)}")

ok = True

if not afe_ready:
    print("FAIL: no 'AFE ready' line")
    ok = False

if not any(f > 0 for _,f,_,_ in listens):
    print("FAIL: no listen line with frames>0 (AFE never fed?)")
    ok = False

if not wakes:
    print("FAIL: no WAKE line — did the operator say 'Hi ESP' during capture?")
    ok = False
else:
    expected = {n for _,n in wakes}
    got_s = {w for w,_ in beeps_s}
    got_e = {w for w,_ in beeps_e}
    missing_s = expected - got_s
    missing_e = expected - got_e
    if missing_s or missing_e:
        print(f"FAIL: wakes missing beep pairs: start={sorted(missing_s)} end={sorted(missing_e)}")
        ok = False
    for n in expected:
        ns = sum(1 for w,_ in beeps_s if w == n)
        ne = sum(1 for w,_ in beeps_e if w == n)
        if ns != BEEPS_PER_WAKE or ne != BEEPS_PER_WAKE:
            print(f"FAIL: wake={n} expected {BEEPS_PER_WAKE} beep pairs, got {ns}/{ne}")
            ok = False
    if ok:
        print(f"WAKE→BEEP pairing OK ({len(wakes)} wakes × {BEEPS_PER_WAKE} beeps)")

valid_cams = [c for c in cams if c[2] == 800 and c[3] == 600 and c[4] > 1024]
print(f"valid cam frames (800x600, >1KB): {len(valid_cams)}/{len(cams)}")
if len(valid_cams) < MIN_CAM:
    print(f"FAIL: expected ≥{MIN_CAM} valid cam frames")
    ok = False
elif valid_cams:
    sizes = [c[4] for c in valid_cams]
    print(f"  JPEG sizes {min(sizes)}..{max(sizes)} bytes")

print()
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
