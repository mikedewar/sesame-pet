# tools/

Pi-side helpers for sesame-pet.

Planned:

- `stream-rx.py` — receive a PCM mic stream from the board over UDP/HTTP and dump to WAV.
- `flash.sh` — wrap `idf.py flash` with a reminder to physically unplug/replug before each flash (this board has no DTR/RTS reset).
- `rec-check.sh` — one-shot "is the mic working" that captures a short clip.
