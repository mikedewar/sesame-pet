# Sesame-pet — session handoff (2026-12-19)

Mike restarted sesame-pet with a proper test framework. Phases 1-3 of the
original 6-phase spec are **done and proven**; phases 4-6 are intentionally
**deferred pending reassessment with Mike**. Nothing is committed yet — he
said "work locally, we can commit later".

## What exists on disk (all untracked except the three M'd files)

- `components/audio_utils/` — pure-C audio helpers (WAV header, peak/RMS/dBFS/clipping) — host- *and* firmware-linkable
- `components/diag_proto/` — pure-C JSON helpers (parse request, escape, response header) — host- *and* firmware-linkable
- `components/diag/` — FreeRTOS diag coordinator; registers commands, reads line-delimited JSON off stdin, replies on stdout. Gated by `CONFIG_SESAME_DIAG_ENABLE` (default n). Built-ins: `ping`, `status`, `system.self_test`, `system.reset`.
- `tools/test_runner.py` — orchestrator. Layers: `host`, `qemu`, `hardware`, `audio`, `camera`, `all`. Emits `test-results/{layer}.{junit.xml,json}`.
- `tools/board_control.py` — host-side JSON round-trip tool. Finds board by VID:PID `303a:1001`. Subcommands: `find`, `reset`, `send`, `shell`.
- `test/host/` (pytest + C binary with 27 unit checks via `test/host/c/Makefile`), `test/qemu/` (placeholder, skips until QEMU installed), `test/hardware/` (real-board round-trip tests for the diag protocol).
- `firmware/sdkconfig.diag` — overlay file; **BUT see trap below** — it is not what toggles diag on.
- `firmware/sdkconfig` — currently has `CONFIG_SESAME_DIAG_ENABLE=y` baked in **by hand** (sed patch). The `sdkconfig.override` carries Wi-Fi PSK and is .gitignored.

## Firmware source edits (minimal, Kconfig-gated)

Three edits in `firmware/main/main.c`, all under `#if CONFIG_SESAME_DIAG_ENABLE`:

1. Added `#include "diag.h"`
2. In the main `app_main()`: `diag_start();` as the SECOND line after `nvs_flash_init()`, i.e. **before** `example_connect()`/`esp_netif_init()`. Reason: Wi-Fi hangs must not lock the board out of diag.
3. In the mic-sanity `app_main()` (the second `app_main` in the file): same — `diag_start();` right after `nvs_flash_init()`.

Plus:
- `firmware/CMakeLists.txt`: `list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/../components")`
- `firmware/main/CMakeLists.txt`: added `diag` to `PRIV_REQUIRES`

The 297 uncommitted lines Mike had in `main.c` at the start were **discarded** (per his instruction).

## Build + flash (exact commands that work)

```bash
source ~/opt/esp-idf/export.sh
cd ~/sesame-pet/firmware
idf.py build            # sdkconfig already has diag=y
idf.py -p /dev/ttyACM0 flash
```

## Test the board

```bash
cd ~/sesame-pet && . .venv/bin/activate
SESAME_SERIAL_PORT=/dev/ttyACM0 python tools/test_runner.py all
# → 7P / 0F / 1S (qemu skipped) / 0E

# or single command:
python tools/board_control.py send ping
python tools/board_control.py send status
python tools/board_control.py send system.self_test
```

## Acceptance against the spec (what's TRUE, what's not yet)

- ✅ Multi-layer runner with machine-readable results
- ✅ Diagnostic JSON interface over USB serial, timeouts, PASS/FAIL, deterministic
- ✅ Firmware build ID exposed (`status.build` comes from git sha via CMakeLists)
- ✅ Host-compilable logic shared with firmware (audio_utils + diag_proto)
- ✅ Board matched by VID:PID
- ✅ Reset via `esptool --before default_reset --after hard_reset` (not PWR button)
- ❌ **Audio/camera `.test` commands are STUBS** — `audio.mic_test`, `audio.speaker_test`, `audio.loopback_test`, `camera.test` are NOT implemented. The spec's mic/speaker/loopback matrix with electrical-vs-acoustic distinction is phase 5 work.
- ⏸ QEMU layer (phase 4) — directory + placeholder test exist, nothing installed
- ⏸ Agent development feedback loop + docs (phase 6)

## Hard-won lessons (already saved to Mike's memory)

- `memory/kconfig-choice-sdkconfig-defaults-trap.md` — extended today: `SDKCONFIG_DEFAULTS` is only consulted when generating a fresh sdkconfig. Once sdkconfig exists, a new overlay entry is silently ignored. Verification trick: `strings build/*.elf | grep <distinctive-log-tag>` — if the feature's log strings aren't in the ELF, Kconfig dropped it.

## Working principles still in force (from the original spec)

- Never confuse successful compilation with successful hardware operation
- Never assume QEMU emulates a peripheral
- Preserve working firmware (don't rewrite main.c unless a test forces it)
- Inspect before modifying
- 3-attempt retry limit before switching to a diagnostic report (phase 3 used 1 of 3)
- Distinguish electrical/software verification from acoustic verification
- Match board by VID:PID (303a:1001) — avoid cross-device flashing
- `sdkconfig.override` is .gitignored (Wi-Fi PSK) — never commit

## Next step when Mike comes back

He'll say either "go on with phase 4" or "actually implement the audio/camera tests" or something else. Either way: **read this file first** and `git status` in `~/sesame-pet` to orient.
