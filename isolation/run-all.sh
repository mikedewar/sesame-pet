#!/usr/bin/env bash
# Isolation test harness: build, flash, and verify each single- or
# multi-peripheral firmware in turn. Pass/fail is automatable from
# captured serial.
#
# Usage: ./run-all.sh [test ...]
#   test ∈ {speaker, mic, camera, loopback, volsweep, mic_cam, spk_cam,
#           triple, wake_triple, wake_doa, sonar, servos}
#   default: all except `servos` (which physically moves hardware — opt-in)
#
# Requires: IDF_PATH exported and idf.py on PATH (source your ESP-IDF
# export.sh first), python3 w/ pyserial, device on $PORT
# (default /dev/ttyACM0).
#
# Noisy on purpose. Each build/flash runs via run_long_step which tails
# the step's log every ~5s and prints the current phase (dep-resolve,
# cmake configure, compile <done>/<total>, linking, idf_size, flashing).
# A fresh `wake_triple` build pulls in esp-sr + the camera graph and
# can take 15–25 min on a Pi — you'll see compile counts tick.

set -u
SELF_DIR="$(cd "$(dirname "$0")" && pwd)"
PORT="${PORT:-/dev/ttyACM0}"
BAUD="${BAUD:-115200}"
PY="${PY:-python3}"
TICK="${TICK:-5}"   # seconds between progress ticks

PASS=0
FAIL=0
RESULTS=()

# Pick the fastest available generator and fan the build out across cores.
# Ninja wins (3-4x faster, better parallel scheduling, nicer logs); fall
# back to Unix Makefiles if ninja isn't installed. -j<nproc> keeps all
# cores busy either way — without it idf.py defaults to serial on make.
JOBS="${JOBS:-$(nproc)}"
if command -v ninja >/dev/null 2>&1; then
    GENERATOR="Ninja"
else
    GENERATOR="Unix Makefiles"
fi
export IDF_CMAKE_GENERATOR="$GENERATOR"

color() { printf "\033[%sm%s\033[0m" "$1" "$2"; }
ok()    { color "32" "PASS"; }
bad()   { color "31" "FAIL"; }
dim()   { color "90" "$1"; }

hms() {
    local s=$1
    printf "%02d:%02d" $((s/60)) $((s%60))
}

# Describe what each test exercises so the operator knows why it's
# running. Edit alongside the TESTS table below if you add one.
describe() {
    case "$1" in
        speaker)     echo "speaker alone: 1 kHz sine on the duplex codec, PA on" ;;
        mic)         echo "mic alone: 32-bit stereo, +42 dB PGA, dBFS peaks" ;;
        camera)      echo "camera alone: 800×600 JPEG bursts, PSRAM FBs" ;;
        loopback)    echo "mic+spk duplex loopback: does spk audibly enter mic?" ;;
        volsweep)    echo "spk volume/amplitude sweep: knee-finding for the amp" ;;
        mic_cam)     echo "mic + cam concurrent: AFE-less mic frames while cam streams" ;;
        spk_cam)     echo "spk + cam concurrent: beeps while cam streams" ;;
        triple)      echo "mic + spk + cam concurrent: 3 scheduled beeps during cam run" ;;
        wake_triple) echo "mic + spk + cam + WakeNet: say \"Hi ESP\" → beeps while cam streams" ;;
        wake_doa)    echo "mic + spk + WakeNet + SRP-PHAT: say \"Hi ESP\" → logs angle + beeps" ;;
        servos)      echo "PCA9685 + speaker: zero all 8 servos, then beep + gentle ±30-tick sweep per channel (rising tone 0→7)" ;;
        sonar)       echo "US-100 sonar alone: UART1 on GPIO43/44, 50 pings @ 10 Hz" ;;
        *)           echo "(no description)" ;;
    esac
}

# Summarise the live state of an idf.py build log: last meaningful
# phase line + compile progress if ninja has started. Prints one line.
build_phase() {
    local log="$1"
    [ -f "$log" ] || { echo "(waiting for log…)"; return; }
    # Compile progress: ninja prints "[123/4567]" on each action line.
    local last_prog
    last_prog=$(grep -oE '\[[0-9]+/[0-9]+\]' "$log" | tail -1)
    if [ -n "$last_prog" ]; then
        echo "compiling $last_prog"
        return
    fi
    # Linking / size / finalize phases (idf.py prints these near the end).
    if grep -q "Generating binary image" "$log"; then
        echo "generating binary image (link + merge)"; return
    fi
    if grep -q "Project build complete" "$log"; then
        echo "build complete — finalizing"; return
    fi
    # CMake configure done line.
    if grep -q "Configuring done" "$log"; then
        echo "cmake configure done — generating build files"; return
    fi
    # Component-manager phases.
    if grep -q "Processing [0-9]\+ dependencies" "$log"; then
        echo "component-manager: resolving $(grep -oE 'Processing [0-9]+ dependencies' "$log" | tail -1 | awk '{print $2}') deps"; return
    fi
    if grep -q "solving dependencies" "$log"; then
        echo "component-manager: solving dependency graph"; return
    fi
    if grep -q "Building ESP-IDF components" "$log"; then
        echo "cmake: configuring components"; return
    fi
    echo "cmake: starting up"
}

# Run `idf.py <args>` inside dir, writing to log, while printing a
# progress line every $TICK seconds. Returns idf.py's exit status.
run_long_step() {
    local label="$1"; shift
    local dir="$1"; shift
    local log="$1"; shift
    # remaining args are passed to idf.py

    local start=$(date +%s)
    # -G picks the generator (ninja if installed, make otherwise). idf.py
    # has no -j flag — parallelism comes from the generator: ninja fans
    # out automatically, make needs CMAKE_BUILD_PARALLEL_LEVEL to escape
    # its -j1 default, which is why cold Unix-Makefiles builds crawl.
    ( cd "$dir" && CMAKE_BUILD_PARALLEL_LEVEL="$JOBS" \
        idf.py -G "$GENERATOR" "$@" > "$log" 2>&1 ) &
    local pid=$!

    # Print first tick immediately so the user sees something.
    local first=1
    while kill -0 "$pid" 2>/dev/null; do
        local now=$(date +%s)
        local elapsed=$((now - start))
        local phase
        phase=$(build_phase "$log")
        if [ $first -eq 1 ]; then
            printf "    %s  t=%s  %s\n" "$label" "$(hms $elapsed)" "$phase"
            first=0
        else
            printf "    %s  t=%s  %s\n" "$label" "$(hms $elapsed)" "$phase"
        fi
        sleep "$TICK"
    done
    wait "$pid"
    local rc=$?
    local elapsed=$(( $(date +%s) - start ))
    if [ $rc -eq 0 ]; then
        printf "    %s  done in %s\n" "$label" "$(hms $elapsed)"
    else
        printf "    %s  FAILED after %s (see %s)\n" "$label" "$(hms $elapsed)" "$log"
    fi
    return $rc
}

run_test_common() {
    local name="$1"
    local capture_secs="$2"
    local verifier_cmd="$3"   # full command (space-separated argv) to invoke
    local dir="$SELF_DIR/$name"

    echo
    echo "=============================================================="
    printf "  TEST: %s  — %s\n" "$name" "$(describe "$name")"
    echo "=============================================================="

    if [ ! -d "$dir" ]; then
        echo "  no such dir: $dir"
        RESULTS+=("$(bad)  $name  (missing)")
        FAIL=$((FAIL+1)); return
    fi

    local logdir="$SELF_DIR/logs"
    mkdir -p "$logdir"
    local buildlog="$logdir/${name}.build.log"
    local flashlog="$logdir/${name}.flash.log"
    local seriallog="$logdir/${name}.serial.log"

    # Nuke the build dir if it was configured for a different cmake
    # generator (ninja ↔ make). Can't switch in-place; cmake would error
    # with "does not match the generator used previously." Detect by
    # presence of build.ninja (ninja) or Makefile (make) at the root.
    if [ -d "$dir/build" ]; then
        local stale=""
        if [ "$GENERATOR" = "Ninja" ] && [ ! -f "$dir/build/build.ninja" ] && [ -f "$dir/build/Makefile" ]; then
            stale="was make, switching to ninja"
        elif [ "$GENERATOR" = "Unix Makefiles" ] && [ -f "$dir/build/build.ninja" ] && [ ! -f "$dir/build/Makefile" ]; then
            stale="was ninja, switching to make"
        fi
        if [ -n "$stale" ]; then
            echo "  $(dim "stale build/ ($stale) — removing to force clean reconfigure")"
            rm -rf "$dir/build"
        fi
    fi

    # Give the operator a heads-up when a cold build is likely.
    if [ ! -d "$dir/build" ]; then
        echo "  $(dim "cold build (no build/ yet) — expect 10–25 min on a Pi for heavy tests")"
    fi

    run_long_step "build  " "$dir" "$buildlog" build
    if [ $? -ne 0 ]; then
        RESULTS+=("$(bad)  $name  (build)")
        FAIL=$((FAIL+1)); return
    fi

    # Report final binary size if idf.py left a size summary.
    local sz_line
    sz_line=$(grep -E "Total image size:|app \+ padding" "$buildlog" 2>/dev/null | tail -1)
    [ -n "$sz_line" ] && printf "    size: %s\n" "$sz_line"

    run_long_step "flash  " "$dir" "$flashlog" -p "$PORT" flash
    if [ $? -ne 0 ]; then
        RESULTS+=("$(bad)  $name  (flash)")
        FAIL=$((FAIL+1)); return
    fi

    echo "  capturing ${capture_secs}s of serial on $PORT …"
    if [ "$name" = "wake_triple" ]; then
        echo "    $(dim "SAY \"Hi ESP\" a couple of times while this runs")"
    fi
    local cap_start=$(date +%s)
    PORT="$PORT" BAUD="$BAUD" CAPTURE="$capture_secs" \
        $PY "$SELF_DIR/capture.py" > "$seriallog" 2>&1
    local cap_elapsed=$(( $(date +%s) - cap_start ))
    printf "    serial: %d lines in %s → %s\n" "$(wc -l < "$seriallog")" "$(hms $cap_elapsed)" "$seriallog"

    echo "  verifying …"
    if eval "$verifier_cmd" "$seriallog"; then
        RESULTS+=("$(ok)  $name")
        PASS=$((PASS+1))
    else
        RESULTS+=("$(bad)  $name  (verify)")
        FAIL=$((FAIL+1))
    fi
}

# Wrappers for the two verifier conventions.
run_test() {
    # verify_<name>.py in $SELF_DIR; reads SERIAL_LOG env + takes log as arg.
    local name="$1"; local secs="$2"; local v="$3"
    run_test_common "$name" "$secs" "PORT=\"$PORT\" SERIAL_LOG=\"$SELF_DIR/logs/${name}.serial.log\" $PY $SELF_DIR/verify_${v}.py"
}

run_test_embedded() {
    local name="$1"; local secs="$2"; local v="$3"
    run_test_common "$name" "$secs" "$PY $v"
}

# Preflight: idf.py must be on PATH. If not, try to source ESP-IDF's
# export.sh ourselves (safe — only affects this script's subshell, not
# the caller's shell). Check common install locations; fail fast with a
# clear message if nothing works.
if ! command -v idf.py >/dev/null 2>&1; then
    for candidate in \
        "${IDF_PATH:-}/export.sh" \
        "$HOME/opt/esp-idf/export.sh" \
        "$HOME/esp/esp-idf/export.sh" \
        "/opt/esp-idf/export.sh"
    do
        if [ -n "$candidate" ] && [ -f "$candidate" ]; then
            echo "  $(dim "sourcing $candidate …")"
            # shellcheck disable=SC1090
            source "$candidate" >/dev/null 2>&1 || true
            command -v idf.py >/dev/null 2>&1 && break
        fi
    done
fi
if ! command -v idf.py >/dev/null 2>&1; then
    echo "ERROR: idf.py not on PATH and couldn't find export.sh to source."
    echo "  Source your ESP-IDF setup first, e.g.:"
    echo "      source ~/opt/esp-idf/export.sh"
    exit 2
fi

TESTS=("$@")
if [ ${#TESTS[@]} -eq 0 ]; then
    TESTS=(speaker mic camera loopback volsweep mic_cam spk_cam triple wake_triple wake_doa sonar)
fi

echo "harness: $(date '+%F %T')  port=$PORT  tick=${TICK}s"
IDF_VER=$(idf.py --version 2>/dev/null | head -1 | sed 's/^ESP-IDF //')
echo "  idf: ${IDF_VER:-unknown}  generator: $GENERATOR  parallel jobs: $JOBS"
if [ "$GENERATOR" = "Unix Makefiles" ]; then
    echo "  $(dim "tip: install ninja (\`sudo apt install ninja-build\`) for ~3-4x faster cold builds")"
fi
echo "  tests: ${TESTS[*]}"

HARNESS_START=$(date +%s)
for t in "${TESTS[@]}"; do
    case "$t" in
        speaker)     run_test speaker  6  speaker  ;;
        mic)         run_test mic      8  mic      ;;
        camera)      run_test camera   12 camera   ;;
        loopback)    run_test loopback 14 loopback ;;
        volsweep)    run_test_embedded volsweep    16 "$SELF_DIR/volsweep/verify.py"    ;;
        mic_cam)     run_test_embedded mic_cam     14 "$SELF_DIR/mic_cam/verify.py"     ;;
        spk_cam)     run_test_embedded spk_cam     14 "$SELF_DIR/spk_cam/verify.py"     ;;
        triple)      run_test_embedded triple      18 "$SELF_DIR/triple/verify.py"      ;;
        wake_triple) run_test_embedded wake_triple 30 "$SELF_DIR/wake_triple/verify.py" ;;
        wake_doa)    run_test_embedded wake_doa    30 "$SELF_DIR/wake_doa/verify.py"    ;;
        sonar)       run_test_embedded sonar       10 "$SELF_DIR/sonar/verify.py"       ;;
        servos)      run_test servos  12 servos ;;
        *) echo "unknown test: $t"; FAIL=$((FAIL+1)); RESULTS+=("$(bad)  $t  (unknown)") ;;
    esac
done

TOTAL_ELAPSED=$(( $(date +%s) - HARNESS_START ))

echo
echo "=============================================================="
echo "  SUMMARY  (total $(hms $TOTAL_ELAPSED))"
echo "=============================================================="
for r in "${RESULTS[@]}"; do echo "  $r"; done
echo "  --------------------------------------------------------------"
echo "  passed: $PASS   failed: $FAIL"
exit $FAIL
