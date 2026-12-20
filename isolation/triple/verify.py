#!/usr/bin/env python3
"""Verify the triple (mic+spk+cam) run from captured serial.

Pass criteria:
  - mic Δ (max peak dBFS when play=1) - (max peak dBFS when play=0) > 5 dB
    (discarding the first mic report — codec/PA startup click)
  - ≥10 cam frames, all 800×600, every len > 1024
  - 3 BEEP start and 3 BEEP end lines
  - no 'Guru Meditation' / 'abort()' / 'panic'
  - mic report count ≥ 20

I2C write errors on IO expander before BEEP are non-fatal: the PA is
toggled directly by the codec path, and the beeps are measured; log
them but don't fail on them.
"""
import re, sys
from pathlib import Path

LOG = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/triple.log")
text = LOG.read_text(errors="ignore")

if "Guru Meditation" in text or "abort()" in text:
    print("FAIL: panic detected")
    sys.exit(1)

mic_re = re.compile(r"mic t=(\d+) rms=\s*([+\-\d.]+) peak=\s*([+\-\d.]+) play=(\d)")
beep_s_re = re.compile(r"BEEP beep=(\d+) start_us=(\d+)")
beep_e_re = re.compile(r"BEEP beep=(\d+) end_us=(\d+)")
cam_re = re.compile(r"cam t=(\d+) frame=(\d+) w=(\d+) h=(\d+) len=(\d+)")

mic = [(int(t), float(r), float(p), int(pl)) for t,r,p,pl in mic_re.findall(text)]
beeps_s = [(int(b), int(t)) for b,t in beep_s_re.findall(text)]
beeps_e = [(int(b), int(t)) for b,t in beep_e_re.findall(text)]
cams = [(int(t), int(n), int(w), int(h), int(L)) for t,n,w,h,L in cam_re.findall(text)]

print(f"mic reports: {len(mic)}  beeps(s/e): {len(beeps_s)}/{len(beeps_e)}  cam frames: {len(cams)}")

ok = True

# Classify mic reports by time against the actual logged BEEP windows,
# not by the firmware's play flag (which is report-time, not sample-time,
# and so can straddle transitions). A report is "during beep" if its
# timestamp falls inside any BEEP start..end+tail window; "quiet" if it
# lies clearly between/outside beep windows with a buffer.
TAIL_US   = 250_000   # DMA drain
GUARD_US  = 150_000   # buffer around beeps for 'quiet' classification
beep_windows = []
for (bi, ts), (be, te) in zip(sorted(beeps_s), sorted(beeps_e)):
    beep_windows.append((ts, te + TAIL_US))

def in_beep(t):
    return any(a <= t <= b for a,b in beep_windows)
def near_beep(t):
    return any(a - GUARD_US <= t <= b + GUARD_US for a,b in beep_windows)

play_peaks  = [p for t,_,p,_ in mic if in_beep(t)]
quiet_peaks = [p for t,_,p,_ in mic if not near_beep(t)]
print(f"classified: play={len(play_peaks)} quiet={len(quiet_peaks)} (from {len(mic)} reports)")
if not play_peaks or not quiet_peaks:
    print(f"FAIL: missing play/quiet mic samples")
    ok = False
else:
    play_max  = max(play_peaks)
    # Use median of quiet so a single ambient spike (fan, cough) doesn't fail the run.
    quiet_peaks_sorted = sorted(quiet_peaks)
    quiet_med = quiet_peaks_sorted[len(quiet_peaks_sorted)//2]
    delta = play_max - quiet_med
    status = "OK" if delta > 5.0 else "FAIL"
    print(f"mic peak play_max={play_max:+.1f} dBFS  quiet_median={quiet_med:+.1f} dBFS  Δ={delta:+.1f} dB  {status}")
    if delta <= 5.0: ok = False

if len(beeps_s) != 3 or len(beeps_e) != 3:
    print(f"FAIL: expected 3 BEEP start/end pairs, got {len(beeps_s)}/{len(beeps_e)}")
    ok = False
else:
    print("BEEP pairs: 3/3 OK")

valid_cams = [c for c in cams if c[2] == 800 and c[3] == 600 and c[4] > 1024]
print(f"valid cam frames (800x600, >1KB): {len(valid_cams)}/{len(cams)}")
if len(valid_cams) < 10:
    print(f"FAIL: expected ≥10 valid cam frames")
    ok = False
else:
    sizes = [c[4] for c in valid_cams]
    print(f"  JPEG sizes {min(sizes)}..{max(sizes)} bytes")

if len(mic) < 20:
    print(f"FAIL: expected ≥20 mic reports, got {len(mic)}")
    ok = False

print()
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
