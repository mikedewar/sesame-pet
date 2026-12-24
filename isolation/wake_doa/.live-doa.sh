#!/usr/bin/env bash
PORT="${PORT:-/dev/ttyACM0}"
BAUD="${BAUD:-115200}"
LOG=~/sesame-pet/isolation/logs/wake_doa.live.log
mkdir -p "$(dirname "$LOG")"
stty -F "$PORT" "$BAUD" cs8 -cstopb -parenb -icanon -echo raw 2>/dev/null
exec stdbuf -oL cat "$PORT" | tee -a "$LOG" | grep --line-buffered -E "WAKE |doa wake="
