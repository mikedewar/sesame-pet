#!/usr/bin/env python3
"""Loopback — pass if mic peak during playing=1 is clearly above the quiet
median (mic actually hearing the speaker through the air).

Uses peak dBFS rather than median RMS: at the quieter (vol=30 / amp=6000)
level a mic report cadence of ~100-200 ms can smear a single 150 ms beep
across play=1 and play=0 windows, dragging the median either way.
Comparing the max play peak to the median silent peak is honest to
"did the mic hear the beep" and robust to ambient spikes.
"""
import os
import re
import statistics
import sys

log = open(os.environ["SERIAL_LOG"]).read()
no_panic = "Guru Meditation" not in log and "abort()" not in log

pat = re.compile(r"rms=\s*([+-]?\d+\.\d+)\s+peak=\s*([+-]?\d+\.\d+)\s+playing=([01])")
play_peaks, silent_peaks = [], []
for m in pat.finditer(log):
    pk = float(m.group(2))
    if int(m.group(3)) == 1:
        play_peaks.append(pk)
    else:
        silent_peaks.append(pk)

if len(play_peaks) < 5 or len(silent_peaks) < 5 or not no_panic:
    print(f"n_play={len(play_peaks)}  n_silent={len(silent_peaks)}  no_panic={no_panic}  FAIL")
    sys.exit(1)

play_max = max(play_peaks)
silent_med = statistics.median(silent_peaks)
delta = play_max - silent_med
print(f"play peak_max={play_max:+.1f} dBFS  silent peak_median={silent_med:+.1f} dBFS  Δ={delta:+.1f} dB")
sys.exit(0 if delta > 5.0 else 1)
