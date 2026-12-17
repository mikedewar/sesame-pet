# Sesame v2 drawings

Exported from the SolidCraft design `sesame-v2.sc`. All dimensions are in mm.

| File | Sheets |
|---|---|
| [`sesame-v2-head.pdf`](sesame-v2-head.pdf) | 1. Head faceplate (front, section, details, mic ports)<br>2. Back: ESP32-S3-CAM pocket, US-100 inserts, bolt tubes<br>3. Print-in-place BOOT / PWR flexure buttons |
| [`sesame-v2-body-parts.pdf`](sesame-v2-body-parts.pdf) | 1. Base: LiPo bay and clips, head and leg pockets, M2.5 inserts, servo pilot holes<br>2. Shell: plate, leg screw holes, PCA9685 standoffs, buck risers<br>3. Shell leg (print 2): tubes, arch, feet, inserts |

The buck converter's hole positions on the shell are estimates; measure the board before printing.

## Mic ports

The ESP32-S3-CAM's two MEMS mics are top-port: the pinhole faces forward, the same way as the camera. Each sits behind
a 3.5 mm slot through the head (R1.75 end over the pinhole, open to the side edge), ringed by a black inlay arc like the
sonar cans. They are 33.4 mm apart, 39.5 mm above the bolt-hole datum. Waveshare's STEP model shows them as bottom-port;
that is wrong for the real board.
