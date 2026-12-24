#!/usr/bin/env bash
# Build the diag-only QEMU firmware image.
#
# Idempotent: cleans build-qemu/ when overlay files are newer than the
# cached sdkconfig, otherwise does a quick incremental build.
#
# Output: firmware/build-qemu/flash_image.bin (merged 4 MB flash blob).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FW="$ROOT/firmware"
BLD="$FW/build-qemu"

: "${IDF_PATH:=$HOME/opt/esp-idf}"
if [[ -z "${IDF_TOOLS_EXPORTED:-}" ]]; then
    # shellcheck disable=SC1091
    source "$IDF_PATH/export.sh" > /dev/null
    export IDF_TOOLS_EXPORTED=1
fi

cd "$FW"

overlays="sdkconfig.defaults sdkconfig.qemu"
needs_full_configure=0
if [[ ! -f "$BLD/sdkconfig" ]]; then
    needs_full_configure=1
else
    for f in $overlays; do
        if [[ "$f" -nt "$BLD/sdkconfig" ]]; then
            needs_full_configure=1
            break
        fi
    done
fi

if [[ "$needs_full_configure" == 1 ]]; then
    echo "[build-qemu] (re)configuring from overlays: $overlays"
    rm -rf "$BLD"
    idf.py -B build-qemu \
        -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.qemu" \
        set-target esp32s3 > /dev/null
fi

idf.py -B build-qemu build

# Merge into a single flat 4MB image for QEMU's `-drive if=mtd`.
python -m esptool --chip esp32s3 merge_bin \
    -o "$BLD/flash_image.bin" \
    --flash_mode dio --flash_size 4MB --flash_freq 80m \
    --fill-flash-size 4MB \
    0x0     "$BLD/bootloader/bootloader.bin" \
    0x8000  "$BLD/partition_table/partition-table.bin" \
    0x10000 "$BLD/sesame-pet.bin" > /dev/null

echo "[build-qemu] ready → $BLD/flash_image.bin"
