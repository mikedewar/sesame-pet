#!/usr/bin/env python3
"""Verify the wake_doa (mic+AFE+spk+DOA) run from captured serial.

Pass criteria:
  - AFE ready + DOA ready lines present
  - at least one 'listen' line with frames > 0 (AFE actually fed)
  - >=1 WAKE line (operator must say 'Hi ESP' during capture)
  - every WAKE has a matching 'doa' line within 0..180 degrees
  - every WAKE has BEEPS_PER_WAKE start/end pairs (default 3)
  - no panic / abort / Guru Meditation
"""
import re
import sys
from pathlib import Path

BEEPS_PER_WAKE = 3

LOG = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/wake_doa.log")
text = LOG.read_text(errors="ignore")

if "Guru Meditation" in text or "abort()" in text or "panic" in text.lower():
    print("FAIL: panic detected")
    sys.exit(1)

afe_ready = "AFE ready" in text
doa_ready = "DOA ready" in text

listen_re = re.compile(r"listen t=(\d+) frames=(\d+) vad_speech=(\d+) wakes=(\d+)")
wake_re   = re.compile(r"WAKE t=(\d+) wake=(\d+)")
doa_re    = re.compile(r"doa wake=(\d+) deg=(-?[\d.]+) dur_ms=(\d+)")
beep_s_re = re.compile(r"BEEP wake=(\d+) beep=(\d+) hz=\d+ start_us=(\d+)")
beep_e_re = re.compile(r"BEEP wake=(\d+) beep=(\d+) end_us=(\d+)")

listens = [(int(t), int(f), int(v), int(w)) for t, f, v, w in listen_re.findall(text)]
wakes   = [(int(t), int(n)) for t, n in wake_re.findall(text)]
doas    = [(int(n), float(d), int(ms)) for n, d, ms in doa_re.findall(text)]
beeps_s = [(int(w), int(b)) for w, b, _ in beep_s_re.findall(text)]
beeps_e = [(int(w), int(b)) for w, b, _ in beep_e_re.findall(text)]

print(f"afe_ready={afe_ready}  doa_ready={doa_ready}  "
      f"listens={len(listens)}  wakes={len(wakes)}  doas={len(doas)}  "
      f"beeps(s/e)={len(beeps_s)}/{len(beeps_e)}")

ok = True

if not afe_ready:
    print("FAIL: no 'AFE ready' line")
    ok = False

if not doa_ready:
    print("FAIL: no 'DOA ready' line (SRP-PHAT init failed?)")
    ok = False

if not any(f > 0 for _, f, _, _ in listens):
    print("FAIL: no listen line with frames>0 (AFE never fed?)")
    ok = False

if not wakes:
    print("FAIL: no WAKE line - did the operator say 'Hi ESP' during capture?")
    ok = False
else:
    expected = {n for _, n in wakes}
    got_doa  = {n for n, _, _ in doas}
    missing_doa = expected - got_doa
    if missing_doa:
        print(f"FAIL: wakes missing DOA line: {sorted(missing_doa)}")
        ok = False
    bad_angle = [(n, d) for n, d, _ in doas if not (0.0 <= d <= 180.0)]
    if bad_angle:
        print(f"FAIL: DOA out of range [0..180]: {bad_angle}")
        ok = False
    else:
        if doas:
            angles = [d for _, d, _ in doas]
            durs   = [ms for _, _, ms in doas]
            print(f"DOA angles: {['%.1f' % a for a in angles]}  "
                  f"range={min(angles):.1f}..{max(angles):.1f}  "
                  f"dur={min(durs)}..{max(durs)} ms")

    got_s = {w for w, _ in beeps_s}
    got_e = {w for w, _ in beeps_e}
    missing_s = expected - got_s
    missing_e = expected - got_e
    if missing_s or missing_e:
        print(f"FAIL: wakes missing beep pairs: start={sorted(missing_s)} end={sorted(missing_e)}")
        ok = False
    for n in expected:
        ns = sum(1 for w, _ in beeps_s if w == n)
        ne = sum(1 for w, _ in beeps_e if w == n)
        if ns != BEEPS_PER_WAKE or ne != BEEPS_PER_WAKE:
            print(f"FAIL: wake={n} expected {BEEPS_PER_WAKE} beep pairs, got {ns}/{ne}")
            ok = False
    if ok:
        print(f"WAKE -> DOA + BEEP OK ({len(wakes)} wakes, "
              f"{len(doas)} angles, {BEEPS_PER_WAKE} beeps each)")

print()
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
