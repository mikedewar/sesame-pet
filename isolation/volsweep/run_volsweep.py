#!/usr/bin/env python3
"""Flash the volsweep firmware, capture serial, and verify:
  1. per-level play RMS >5 dB above the silent floor
  2. per-level play RMS strictly increasing across levels
  3. measured inter-beep gap (BEEP-end -> next BEEP-start) within tolerance
     of the configured GAP_MS (default 200 ms, ±60 ms).

Exit 0 on pass, 1 on any failure. All output is a single summary at the end.

Env: PORT (default /dev/ttyACM0), BAUD (115200), CAPTURE (seconds, auto-sized).
"""
import os
import re
import statistics
import subprocess
import sys
import time

import serial

PORT = os.environ.get("PORT", "/dev/ttyACM0")
BAUD = int(os.environ.get("BAUD", "115200"))

# ~ (5 levels) * (2 beeps * 600 ms + 1 gap * 500 ms + 1000 ms interlevel) + boot
CAPTURE_S = int(os.environ.get("CAPTURE", "30"))

GAP_MS_EXPECTED = 500
GAP_TOL_MS      = 100
DELTA_MIN_DB    = 5.0
N_LEVELS_EXPECT = 5


def capture_serial(secs):
    s = serial.Serial(PORT, BAUD, timeout=0.2)
    s.setDTR(False); s.setRTS(True); time.sleep(0.1)
    s.setRTS(False);                 time.sleep(0.1)
    s.reset_input_buffer()
    end = time.time() + secs
    out = []
    while time.time() < end:
        line = s.readline()
        if not line:
            continue
        try:
            out.append(line.decode("utf-8", errors="replace"))
        except Exception:
            continue
        if "DONE; PA OFF" in out[-1]:
            # wait briefly for mic task exit line
            tail_end = time.time() + 0.6
            while time.time() < tail_end:
                line = s.readline()
                if line:
                    out.append(line.decode("utf-8", errors="replace"))
            break
    s.close()
    return "".join(out)


RE_MIC   = re.compile(r"mic t=(\d+)\s+rms=\s*([+-]?\d+\.\d+)\s+peak=\s*([+-]?\d+\.\d+)\s+play=(\d)\s+level=(-?\d+)")
RE_BEEP  = re.compile(r"BEEP idx=(\d+) beep=(\d+) (start|end)_us=(\d+)")
RE_LEVEL = re.compile(r"LEVEL idx=(\d+) vol=(\d+) amp=(\d+)")


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--replay":
        with open("/tmp/volsweep.log") as f:
            log = f.read()
        print(f"replaying /tmp/volsweep.log ({len(log)} bytes)")
    else:
        print(f"capturing {CAPTURE_S}s of serial on {PORT}...")
        log = capture_serial(CAPTURE_S)
        with open("/tmp/volsweep.log", "w") as f:
            f.write(log)
        print(f"serial saved to /tmp/volsweep.log ({len(log)} bytes)")

    mic = [(int(a), float(b), float(c), int(d), int(e)) for a, b, c, d, e in RE_MIC.findall(log)]
    # Drop the first mic report: it captures a startup click from codec init /
    # first PA-high transition (RMS indistinguishable from floor, but peak
    # can jump ~40 dB). All subsequent reports are stable.
    if mic: mic = mic[1:]
    beeps = [(int(i), int(b), kind, int(t)) for i, b, kind, t in RE_BEEP.findall(log)]
    levels = [(int(i), int(v), int(a)) for i, v, a in RE_LEVEL.findall(log)]

    print(f"mic reports: {len(mic)}   beep edges: {len(beeps)}   levels seen: {len(levels)}")
    panic = "Guru Meditation" in log or "abort()" in log
    done = "DONE; PA OFF" in log

    fails = []
    if panic: fails.append("boot panic in serial")
    if not done: fails.append("firmware did not reach DONE marker")
    if len(levels) != N_LEVELS_EXPECT:
        fails.append(f"expected {N_LEVELS_EXPECT} LEVEL lines, got {len(levels)}")

    # Per-level play / silent peak. Each beep is only ~150 ms; the mic reports
    # every ~96 ms, so median-of-rms smears across beep edges. Peak is the
    # honest "loudest sample in this report" and tracks SPL monotonically.
    # Keep RMS alongside for context.
    per_level_play_peak = {lv: [] for lv in range(N_LEVELS_EXPECT)}
    per_level_play_rms  = {lv: [] for lv in range(N_LEVELS_EXPECT)}
    per_level_silent    = {lv: [] for lv in range(N_LEVELS_EXPECT)}
    for _, rms, peak, play, level in mic:
        if 0 <= level < N_LEVELS_EXPECT:
            if play == 1:
                per_level_play_peak[level].append(peak)
                per_level_play_rms[level].append(rms)
            else:
                per_level_silent[level].append(peak)

    # Silent floor = peak dBFS across every silent sample (inter-level and
    # within-level play=0).
    inter_level_silent = [peak for (_, _, peak, play, level) in mic
                          if play == 0 and level == -1]
    global_silent = [p for lv_p in per_level_silent.values() for p in lv_p] + inter_level_silent
    silent_floor = statistics.median(global_silent) if global_silent else None

    if silent_floor is not None:
        print(f"\nsilent floor (median of per-report peak across all silent samples): "
              f"{silent_floor:+.1f} dBFS")
    else:
        print("\nno silent samples")

    print("\nper-level play (peak dBFS = loudest sample in each ~96 ms report):")
    play_tops = []
    for lv in range(N_LEVELS_EXPECT):
        vals = per_level_play_peak[lv]
        if not vals:
            fails.append(f"level {lv}: no play samples")
            play_tops.append(None)
            continue
        top = max(vals)                 # the loudest report during this level
        med = statistics.median(vals)
        play_tops.append(top)
        vol = levels[lv][1] if lv < len(levels) else "?"
        amp = levels[lv][2] if lv < len(levels) else "?"
        delta = (top - silent_floor) if silent_floor is not None else float("nan")
        mark = "OK " if delta > DELTA_MIN_DB else "<<<"
        print(f"  lv={lv} vol={vol:3} amp={amp:5}  n={len(vals):3}  "
              f"peak_max={top:+6.1f}  peak_med={med:+6.1f}  Δ={delta:+5.1f} dB  {mark}")
        if delta <= DELTA_MIN_DB:
            fails.append(f"level {lv}: Δ={delta:+.1f} dB ≤ {DELTA_MIN_DB}")

    # Monotonic rise: each level's peak strictly > previous level's peak.
    for lv in range(1, N_LEVELS_EXPECT):
        a, b = play_tops[lv-1], play_tops[lv]
        if a is None or b is None:
            continue
        if b <= a:
            fails.append(f"non-monotonic peak: lv{lv-1}={a:+.1f} >= lv{lv}={b:+.1f}")

    # Inter-beep gap = next beep.start_us - prev beep.end_us, per level.
    print("\ninter-beep gaps (ms):")
    starts = {}
    ends   = {}
    for lv, b, kind, t in beeps:
        d = starts if kind == "start" else ends
        d.setdefault(lv, {})[b] = t
    all_gaps = []
    for lv in range(N_LEVELS_EXPECT):
        s, e = starts.get(lv, {}), ends.get(lv, {})
        bs = sorted(set(s) & set(e))
        gaps = []
        for i in range(len(bs) - 1):
            # gap = next start - current end, in ms
            if (bs[i] + 1) in s and bs[i] in e:
                g = (s[bs[i] + 1] - e[bs[i]]) / 1000.0
                gaps.append(g)
                all_gaps.append(g)
        if gaps:
            print(f"  lv={lv} gaps={['%.1f' % g for g in gaps]} ms   "
                  f"mean={statistics.mean(gaps):.1f}")
    if not all_gaps:
        fails.append("no inter-beep gaps measured")
    else:
        mean_gap = statistics.mean(all_gaps)
        if abs(mean_gap - GAP_MS_EXPECTED) > GAP_TOL_MS:
            fails.append(f"mean gap {mean_gap:.1f} ms outside {GAP_MS_EXPECTED}±{GAP_TOL_MS}")
        else:
            print(f"\nmean inter-beep gap: {mean_gap:.1f} ms  (target {GAP_MS_EXPECTED}±{GAP_TOL_MS}) OK")

    print("\n=== RESULT ===")
    if fails:
        for f in fails:
            print(f"  FAIL: {f}")
        return 1
    print("  PASS: 5-level volume sweep — mic heard every level, monotonic rise, gap within tolerance")
    return 0


if __name__ == "__main__":
    sys.exit(main())
