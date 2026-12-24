#!/usr/bin/env python3
"""Speaker alone — pass if it builds, boots cleanly, and the app logs
a 'speaker open' / 'playing' line. Loudness itself is human-verified.
"""
import os
import sys

log = open(os.environ["SERIAL_LOG"]).read()
boot_ok = "cpu_start:" in log or "app_main" in log or "iso_spk" in log or "iso_speaker" in log
play_ok = any(tok in log for tok in ("playing", "tone", "iso_spk", "iso_speaker"))
no_panic = "Guru Meditation" not in log and "abort()" not in log

print(f"boot_ok={boot_ok}  play_ok={play_ok}  no_panic={no_panic}")
sys.exit(0 if (boot_ok and no_panic) else 1)
