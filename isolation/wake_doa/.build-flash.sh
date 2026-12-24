#!/usr/bin/env bash
set -e
source ~/opt/esp-idf/export.sh > /dev/null 2>&1
cd ~/sesame-pet/isolation/wake_doa
export CMAKE_BUILD_PARALLEL_LEVEL="$(nproc)"
GEN="Ninja"
command -v ninja >/dev/null 2>&1 || GEN="Unix Makefiles"
export IDF_CMAKE_GENERATOR="$GEN"
echo "[build-step] start $(date -Iseconds)  generator=$GEN jobs=$CMAKE_BUILD_PARALLEL_LEVEL"
idf.py --version 2>&1 | head -1
idf.py -G "$GEN" build >> ~/sesame-pet/isolation/logs/wake_doa.build.log 2>&1
rc=$?
echo "[build-step] exit=$rc  $(date -Iseconds)"
if [ $rc -ne 0 ]; then exit $rc; fi
echo "[flash-step] flashing /dev/ttyACM0  $(date -Iseconds)"
idf.py -p /dev/ttyACM0 flash >> ~/sesame-pet/isolation/logs/wake_doa.flash.log 2>&1
rc=$?
echo "[flash-step] exit=$rc  $(date -Iseconds)"
exit $rc
