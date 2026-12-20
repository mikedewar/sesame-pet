#!/usr/bin/env bash
# Isolation test harness: build, flash, and verify each single-peripheral
# firmware in turn. Pass/fail is automatable from captured serial.
#
# Usage: ./run-all.sh [test ...]
#   test ∈ {speaker, mic, camera, loopback}
#   default: all four in order
#
# Requires: IDF_PATH exported and idf.py on PATH, python3 w/ pyserial,
# device on $PORT (default /dev/ttyACM0).

set -u
SELF_DIR="$(cd "$(dirname "$0")" && pwd)"
PORT="${PORT:-/dev/ttyACM0}"
BAUD="${BAUD:-115200}"
PY="${PY:-python3}"

PASS=0
FAIL=0
RESULTS=()

color() { printf "\033[%sm%s\033[0m" "$1" "$2"; }
ok()   { color "32" "PASS"; }
bad()  { color "31" "FAIL"; }

run_test() {
    local name="$1"
    local capture_secs="$2"
    local verifier="$3"
    local dir="$SELF_DIR/$name"

    echo
    echo "=============================================================="
    echo "  TEST: $name"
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

    echo "  building..."
    ( cd "$dir" && idf.py build ) > "$buildlog" 2>&1
    if [ $? -ne 0 ]; then
        echo "  build failed  (see $buildlog)"
        RESULTS+=("$(bad)  $name  (build)")
        FAIL=$((FAIL+1)); return
    fi

    echo "  flashing on $PORT..."
    ( cd "$dir" && idf.py -p "$PORT" flash ) > "$flashlog" 2>&1
    if [ $? -ne 0 ]; then
        echo "  flash failed  (see $flashlog)"
        RESULTS+=("$(bad)  $name  (flash)")
        FAIL=$((FAIL+1)); return
    fi

    echo "  capturing ${capture_secs}s of serial..."
    PORT="$PORT" BAUD="$BAUD" CAPTURE="$capture_secs" \
        $PY "$SELF_DIR/capture.py" > "$seriallog" 2>&1

    echo "  verifying ($verifier)..."
    if PORT="$PORT" SERIAL_LOG="$seriallog" \
        $PY "$SELF_DIR/verify_${verifier}.py"; then
        RESULTS+=("$(ok)  $name")
        PASS=$((PASS+1))
    else
        RESULTS+=("$(bad)  $name  (verify)")
        FAIL=$((FAIL+1))
    fi
}

run_test_embedded() {
    # For tests whose verifier lives inside the project dir (not verify_<n>.py).
    local name="$1"
    local capture_secs="$2"
    local verifier_path="$3"
    local dir="$SELF_DIR/$name"

    echo
    echo "=============================================================="
    echo "  TEST: $name"
    echo "=============================================================="
    if [ ! -d "$dir" ]; then
        echo "  no such dir: $dir"
        RESULTS+=("$(bad)  $name  (missing)"); FAIL=$((FAIL+1)); return
    fi
    local logdir="$SELF_DIR/logs"; mkdir -p "$logdir"
    local buildlog="$logdir/${name}.build.log"
    local flashlog="$logdir/${name}.flash.log"
    local seriallog="$logdir/${name}.serial.log"

    echo "  building..."
    ( cd "$dir" && idf.py build ) > "$buildlog" 2>&1
    if [ $? -ne 0 ]; then
        echo "  build failed  (see $buildlog)"
        RESULTS+=("$(bad)  $name  (build)"); FAIL=$((FAIL+1)); return
    fi
    echo "  flashing on $PORT..."
    ( cd "$dir" && idf.py -p "$PORT" flash ) > "$flashlog" 2>&1
    if [ $? -ne 0 ]; then
        echo "  flash failed  (see $flashlog)"
        RESULTS+=("$(bad)  $name  (flash)"); FAIL=$((FAIL+1)); return
    fi
    echo "  capturing ${capture_secs}s of serial..."
    PORT="$PORT" BAUD="$BAUD" CAPTURE="$capture_secs" \
        $PY "$SELF_DIR/capture.py" > "$seriallog" 2>&1
    echo "  verifying ($verifier_path)..."
    if $PY "$verifier_path" "$seriallog"; then
        RESULTS+=("$(ok)  $name"); PASS=$((PASS+1))
    else
        RESULTS+=("$(bad)  $name  (verify)"); FAIL=$((FAIL+1))
    fi
}

TESTS=("$@")
if [ ${#TESTS[@]} -eq 0 ]; then
    TESTS=(speaker mic camera loopback volsweep mic_cam spk_cam triple)
fi

for t in "${TESTS[@]}"; do
    case "$t" in
        speaker)  run_test speaker  6  speaker  ;;
        mic)      run_test mic      8  mic      ;;
        camera)   run_test camera   12 camera   ;;
        loopback) run_test loopback 14 loopback ;;
        volsweep) run_test_embedded volsweep 16 "$SELF_DIR/volsweep/verify.py" ;;
        mic_cam)  run_test_embedded mic_cam  14 "$SELF_DIR/mic_cam/verify.py"  ;;
        spk_cam)  run_test_embedded spk_cam  14 "$SELF_DIR/spk_cam/verify.py"  ;;
        triple)   run_test_embedded triple   18 "$SELF_DIR/triple/verify.py"   ;;
        *) echo "unknown test: $t"; FAIL=$((FAIL+1)); RESULTS+=("$(bad)  $t  (unknown)") ;;
    esac
done

echo
echo "=============================================================="
echo "  SUMMARY"
echo "=============================================================="
for r in "${RESULTS[@]}"; do echo "  $r"; done
echo "  --------------------------------------------------------------"
echo "  passed: $PASS   failed: $FAIL"
exit $FAIL
