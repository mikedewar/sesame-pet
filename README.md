# sesame-pet

![sesame-pet, rendered in SolidCraft](docs/images/sesame-pet-hero.png)

Dedicated firmware for the **Sesame robot pet** — a Waveshare ESP32-S3-CAM-OV5640 that gives the [Sesame robot](https://github.com/dorianborian/sesame-robot) eyes, ears, and (eventually) a voice.

Replaces the original ESP32-S2 Mini servo controller with a single more capable board that handles camera, mic, servo bus (via PCA9685), and sonar on one ESP32-S3.

## Hardware

- **Board:** [Waveshare ESP32-S3-CAM-OV5640](https://www.waveshare.com/wiki/ESP32-S3-CAM-OVxxxx) (ESP32-S3-WROOM-1 + OV5640 camera + onboard I2S codec + mic + PSRAM + onboard USB-C charger)
- **Servos:** 10× MG90S via PCA9685 16-ch PWM driver on shared I2C (GPIO 7 SDA / 8 SCL)
- **Sonar:** US-100 on UART (9600 8N1, 3.3V native)
- **Power:** 3.7V 1200mAh LiPo (PicoBlade) into the board's MX1.25 battery header; separate 7.4V Bambu pack → LM2596 (5V) → PCA9685 V+ for servo rail; common ground throughout
- **PWR button is soft-latch, not reset** — USB-only reset via `esptool --after hard_reset` (details in [`docs/hardware/esp32-s3-cam.md`](docs/hardware/esp32-s3-cam.md#pwr-button-is-soft-off-not-reset))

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
cp sdkconfig.override.example sdkconfig.override   # fill in Wi-Fi SSID + PSK
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

`sdkconfig.override` is **gitignored** — it carries the Wi-Fi PSK. Don't commit it.

On this Pi the board enumerates as `/dev/ttyACM0` (USB JTAG/serial, VID:PID `303a:1001`).

If the board gets stuck (soft-latch PWR button in the off state), a touch-free reset:

```bash
esptool.py --chip esp32s3 --port /dev/ttyACM0 --before default_reset --after hard_reset run
```

## What it does today

The baseline is the working camera stream that was flashed on 2026-12-14 after a long bring-up (recorded in [`docs/camera-build-history.md`](docs/camera-build-history.md)):

- `GET http://<ip>:81/stream` — multipart MJPEG, 800×600, JPEG quality 12, sensor-side encoded.
- `GET http://<ip>:80/` — minimal viewer page.
- `GET http://<ip>:80/capture` — single-frame JPEG.
- `GET http://<ip>:80/af` — trigger OV5640 autofocus (one-shot).
- `GET http://<ip>:80/af/status` — focus status JSON.

Served to the Pi at [`http://pi-diane:8778/`](http://pi-diane:8778/) via `~/.diane/esp32-cam/serve.py` (reads `ESP32_CAM_IP` env).

## Status

- [x] Repo scaffolded
- [x] Camera MJPEG stream (vendored working firmware, 2026-12-16)
- [ ] WiFi provisioning via BLE or captive portal (currently hardcoded in `sdkconfig.override`)
- [ ] Mic PCM streamer over the same Wi-Fi link (parallel to MJPEG)
- [ ] PCA9685 servo driver (port of Adafruit driver → native ESP-IDF I²C)
- [ ] US-100 sonar driver
- [ ] HTTP control surface for servos (see [`sesame-robot-control`](https://github.com/mikedewar/sesame-robot))
- [ ] High-level behaviour loop
- [ ] Stream-wedge watchdog (long-lived `:81/stream` can hang on dropped client)

## License

MIT — see [`LICENSE`](LICENSE).
