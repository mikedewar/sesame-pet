# sesame-pet

Dedicated firmware for the **Sesame robot pet** — a Waveshare ESP32-S3-CAM-OV5640 that gives the [Sesame robot](https://github.com/dorianborian/sesame-robot) eyes, ears, and (eventually) a voice.

Replaces the original ESP32-S2 Mini servo controller with a single more capable board that handles camera, mic, servo bus (via PCA9685), and sonar on one ESP32-S3.

## Hardware

- **Board:** [Waveshare ESP32-S3-CAM-OV5640](https://www.waveshare.com/wiki/ESP32-S3-CAM-OVxxxx) (ESP32-S3-WROOM-1 + OV5640 camera + onboard I2S codec + mic + PSRAM + onboard USB-C charger)
- **Servos:** 10× MG90S via PCA9685 16-ch PWM driver on shared I2C (GPIO 7 SDA / 8 SCL)
- **Sonar:** US-100 on UART (9600 8N1, 3.3V native)
- **Power:** 3.7V 1200mAh LiPo (PicoBlade) into the board's MX1.25 battery header; separate 7.4V Bambu pack → LM2596 (5V) → PCA9685 V+ for servo rail; common ground throughout
- **No DTR/RTS reset** — every reflash requires a physical USB unplug/replug

See [`docs/wiring.md`](docs/wiring.md) for the full power + signal topology.

## Layout

```
firmware/   ESP-IDF v5.5 project — the firmware that runs on the board
tools/      Pi-side helpers (flash wrapper, stream receiver, test scripts)
docs/       Wiring, pinout, protocol notes; hardware/drawings/ has the printed-part drawings (PDF)
```

## Build & flash

Requires [ESP-IDF v5.5.1](https://docs.espressif.com/projects/esp-idf/en/v5.5.1/esp32s3/) installed and sourced.

```bash
cd firmware
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

On this Pi the board enumerates as `/dev/ttyACM0` (USB JTAG/serial, VID:PID `303a:1001`).

## Status

- [x] Repo scaffolded
- [ ] Minimal mic sanity firmware (open codec, log frame counts)
- [ ] WiFi mic PCM streamer (parallel to the existing MJPEG proxy at `pi-diane:8778`)
- [ ] Camera path re-integrated
- [ ] PCA9685 servo driver (port from `ESP32Servo` → `Adafruit_PWMServoDriver`-equivalent)
- [ ] US-100 sonar driver
- [ ] High-level behaviour loop

## License

MIT — see [`LICENSE`](LICENSE).
