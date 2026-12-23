# Waveshare ESP32-S3-CAM-OV5640

The MCU board for sesame-pet. It replaces the original ESP32-S2 Mini servo-only controller and adds a camera, mic, and onboard charging.

## Identity

- **Marketing name:** Waveshare ESP32-S3-CAM-OV5640 V1.1 (sold by Pi Hut rebadged).
- **Full module SKU:** `WS-OV5640CSP-8225N-VC`
  - WS = Waveshare
  - OV5640 = sensor
  - CSP = Chip-Scale Package (bare die, no housing)
  - 8225 = lens code (~2.25 mm focal length, ~80° diagonal FOV)
  - **N = no IR-cut filter** (explains the purple cast seen in daylight frames — an IR-cut filter would clean it)
  - VC = Voice-Coil autofocus motor
- **Wiki:** <http://www.waveshare.com/wiki/ESP32-S3-CAM-OVxxxx>

## Parts on the board

- **ESP32-S3R8** — dual-core LX7, Wi-Fi, BLE, 8 MB in-package PSRAM
- **16 MB SPI flash**
- **OV5640** camera sensor (5 MP, voice-coil AF, DVP parallel interface)
- **ES8311** audio codec
- **Dual MEMS mics** (feeds the ES8311 as I²S)
- **CH32V003** RISC-V IO expander (gates power rails for the camera and other peripherals)
- **ETA6098** USB-C power-path + single-cell LiPo charger
- **MP1605** 3.3 V buck regulator
- **MX1.25 battery header** for a single 3.7 V 1S LiPo
- **PWR button** (soft-latch via CH32V003 EXIO5 → ETA6098 EN)
- **Native USB-JTAG/serial** (always-on hardware block)

## USB identity

- VID:PID `303a:1001` (Espressif USB JTAG/serial debug unit)
- On this Pi it enumerates as `/dev/ttyACM0`
- MAC address of our board: `90:70:69:FE:57:28`

The USB endpoint only exposes serial + JTAG. **There is no USB audio class** — the mic is only reachable via I²S from the ESP32, not the Pi.

## PWR button is soft-off, not reset

**Critical gotcha.** The PWR button is an ETA6098 soft-latch push-to-toggle: short press = ON, long press ≥ 2 s = OFF. **It is NOT connected to the ESP32's RESET line.**

Consequences:

- Unplugging USB can leave the board latched **off**. Plugging back in enumerates the native USB-JTAG unit (that block is always-on) so `/dev/ttyACM0` appears and `lsusb` shows `303a:1001`, but the ESP32 CPU is **not running** — serial silent, no Wi-Fi.
- A quick tap may not toggle it on. A 1–2 s hold is more reliable, or hold while plugging USB.
- **esptool's DTR/RTS reset does NOT work** on this board — nothing connects the USB-serial control lines to the ESP32's RESET.

### Reliable recovery from the Pi

```bash
esptool.py --chip esp32s3 --port /dev/ttyACM0 \
  --before default_reset --after hard_reset run
```

The `hard_reset` pulses the chip's RESET line via the JTAG unit, bypassing the PWR button entirely. 10 seconds, no human hand needed.

### What the current camera driver fixed

Under the legacy `esp32-camera` component, USB reset works again — no more physical unplug/replug between flashes. So: once you're on the `esp32-camera` path, normal `idf.py flash` loops are back on the menu.

## Flash prerequisites

`esptool` on Debian ships without `stub_flasher_32s3.json` (and s2/32/s3beta2). Without the stub, `read_flash` runs at ROM speed (~3 KB/s) regardless of baud. Fix: grab the stub from upstream esptool v4.7.0 tag and drop into `/usr/lib/python3/dist-packages/esptool/targets/stub_flasher/`.

## Pin map (DVP camera)

From the Waveshare BSP, verified working with `esp32-camera` v2.2.0:

| Signal | GPIO |
|--------|-----:|
| XCLK   | 38   |
| PCLK   | 41   |
| VSYNC  | 17   |
| HREF   | 18   |
| D0     | 45   |
| D1     | 47   |
| D2     | 48   |
| D3     | 46   |
| D4     | 42   |
| D5     | 40   |
| D6     | 39   |
| D7     | 21   |
| SCCB (SDA/SCL) | shared I²C bus (7 / 8) |

In ESP-IDF sdkconfig, this means `CONFIG_EXAMPLE_SELECT_CUSTOMIZED_DEV_BOARD=y` + the `CONFIG_EXAMPLE_DVP_*_PIN` set. Without the "customised dev board" flag the pin overrides are silently ignored.

## Shared I²C bus

GPIO 7 (SDA) / GPIO 8 (SCL) is the shared bus. Known devices:

| Device              | Addr          | Notes |
|---------------------|---------------|-------|
| OV5640 (SCCB)       | 0x3C / 0x3D   | On-board camera |
| CH32V003 IO expander| (board-level) | Must be initialised by `bsp_io_expander_init()` before the camera has power |
| PCA9685 servo PWM   | 0x40          | External, added for sesame |

No extra pull-ups — the OV5640 breakout already has them. **Do not start a second bus.**

## GPIO blacklist

Pins to avoid for new wiring on this variant:

- **43, 44** — USB-serial console. Using them kills the only JTAG/serial path.
- All DVP camera pins (see table above).
- **7, 8** — shared I²C.
- Strapping pins (0, 3, 45, 46) — avoid for inputs that are hot at boot.

US-100 UART (sonar) uses the physical **UART header** on the board — IO43 (TXD) + IO44 (RXD) remuxed onto `UART_NUM_1`. Safe because `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y` routes the console over USB-JTAG, freeing UART0's pins. See [`us-100-sonar.md`](us-100-sonar.md).

## Memory

- Flash is **16 MB**. Sdkconfig must set `CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`. The default 2 MB fails against the 5 MB factory partition table.
- PSRAM is **Octal 80 MHz** (`CONFIG_SPIRAM=y`, `CONFIG_SPIRAM_MODE_OCT=y`, `CONFIG_SPIRAM_SPEED_80M=y`). Mandatory for image or audio buffers — OV5640 YUV422 at 800×600 is ~1.9 MB per buffer; the mic buffer at 4 ch × 16 kHz × 16-bit × 32 ms is ~4 KB per chunk but the AFE feed needs much more. Internal SRAM is only ~400 KB.

## Console

`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y` routes `ESP_LOG` output to the on-board USB-serial-JTAG endpoint, so logs reach `/dev/ttyACM0` without an external USB-UART bridge. Default UART0 pins aren't exposed over USB.

## Factory firmware and rollback

The board ships with `examples/ESP-IDF-v5.5.1/05_lvgl_brookesia`, a touchscreen LVGL launcher. **It has no SoftAP, BLE, or serial Wi-Fi provisioning fallback** — creds must be entered via the LCD, which this unit doesn't have. That's why a clean reflash was needed day 1.

Rollback artifacts:

- `~/esp32s3-pihut-camera/factory_app_1MB.bin` — a 1 MB sample of the original firmware (SHA256 `319f9f94…cb4d5d`).
- Full `Factory.bin` images (16 MB or per-LCD-size partials) in the Waveshare repo under `ESP32-S3-CAM-OVxxxx/`. Flash with `esptool write_flash 0x0 Factory.bin`.

## Battery connector

**PicoBlade and "MX1.25" ARE mechanically mate-compatible** — both are 1.25 mm pitch with the same shell. The PiHut LiPo's Molex PicoBlade (series 51021) plugs straight into the Waveshare's MX1.25 header.

**JST-GH is a different 1.25 mm connector and does NOT mate** — do not confuse them.

**Polarity is NOT standardised across vendors.** Before plugging in **any** 1S LiPo:

1. Meter the battery wires: red probe = expected +, should read +3.7–4.2 V.
2. Meter the board's BAT+/BAT− silkscreen.
3. Only then plug in.

A reversed LiPo kills the ETA6098 in under a second and may vent the cell.

If a crimped PicoBlade is reversed: push the retention tab with a jeweller's screwdriver, slide the contact back out of the housing, swap, re-seat. No soldering.

## ETA6098 input range

- Typical: 4.5–5.5 V
- OVP: ~5.89 V
- Absolute max: 6.27 V
- The 32 V "standoff" in the datasheet is survival-only, not continuous.

This is why **the 7.4 V Bambu servo-pack cannot feed the board's VIN directly.** You can feed the USB-C 5 V input from the LM2596 if you've set the trimpot to ~5.0 V first (see [`lm2596-buck.md`](lm2596-buck.md)), but for sesame-pet v2 the chosen topology is a **separate 1S LiPo** on the MX1.25 header, and the big 7.4 V pack feeds only the servo rail.

## Wi-Fi

- The current firmware joins Mike's `M&M Domestica` network via credentials pulled from the Pi's NetworkManager config (PSK stored at `~/esp32s3-pihut-camera/.psk`, chmod 600; never `cat`'d into model context).
- **DHCP is not sticky.** The board joins fresh each boot and takes whatever the eero hands out. Recent leases: `.26` (2026-12-13), `.36` (2026-12-14). The only stable identifier is the MAC.
- **mDNS does not currently work.** The example declares `esp-web.local` but the mdns service doesn't respond on the LAN (confirmed 2026-12-13). Don't rely on hostnames.

### Finding the current IP

```bash
sudo arp-scan --interface=wlan0 --localnet | grep -i 90:70:69:fe:57:28
# or read the serial boot log for the "Got IPv4 event" line
```

### Longer-term fix options (not yet done)

- DHCP reservation in the eero for `90:70:69:FE:57:28`.
- Patch the firmware to call `esp_netif_dhcpc_stop` + `esp_netif_set_ip_info` with a fixed address.

## Stream proxy

MJPEG lives on port 81 of the camera itself; we proxy it onto the Pi for Tailscale access:

- `~/.diane/esp32-cam/serve.py` — Python `http.server` wrapper, systemd user service `esp32-cam-proxy.service`.
- Reads `ESP32_CAM_IP` env (default `192.168.4.36`). Restart with a new IP: `ESP32_CAM_IP=<new> systemctl --user restart esp32-cam-proxy`.
- Publicly viewable at `http://pi-diane:8778/` (stream) and `/raw` (JSON).

## Stream wedge (unresolved, 2026-12-15)

`:81/stream` can hang indefinitely after a dropped client — the httpd worker gets stuck on `httpd_resp_send_chunk` to a dead socket and never releases the framebuffer. Direct `/capture` still works. Recovery today is a USB power-cycle. Worth adding a keepalive/watchdog if it recurs.

## Battery telemetry

VBAT is **not** on an ESP32 ADC. It is read via the CH32V003 I/O expander's ADC at **register `0x06`**, exposed through the BSP as `bsp_get_io_expander_adc()` (returns 0-1023, 10-bit).

**Calibration (two-point, 2026-12-22):**

| Condition | Meter | raw |
|---|---|---|
| 1S LiPo, no USB-C, resting | 3.40 V | 396 |
| 1S LiPo + USB-C, charging | 4.08 V | 422 |

- **Slope:** `(4080 − 3400) / (422 − 396) = 26.15 mV per count`
- **Intercept:** `−6961 mV`
- **Formula:** `vbat_mv = 26.15 * raw − 6961`  (equivalently `(680 * raw − 181000) / 26` for integer firmware)

The slope implies an on-board divider of roughly **1:8** into the CH32V003's ADC. Full-scale (raw=1023) ≈ 19.8 V, which gives Waveshare headroom to also sample VIN. Needs confirming with a top-of-charge anchor at ~4.2 V and a deep-discharge anchor; linearity below 3.3 V is not yet verified.

### Operating thresholds (1S LiPo, 3.7 V nominal)

"3.7 V" is the chemistry's **nominal average**, not its minimum. The real envelope for a single LiPo cell:

- **4.20 V** — fully charged (ETA6098 CC/CV termination)
- **3.85 V** — ~50% SoC
- **3.30 V** — ~5% SoC, time to stop drawing
- **3.00 V** — damage threshold; repeated excursions permanently lose capacity
- **2.50 V** — bricked

**Firmware policy:**

| raw | vbat (mV) | action |
|---|---|---|
| ≥ 425 | ≥ 4150 | **full** — stop charging indicator logic can clear |
| 395 – 425 | 3350 – 4150 | normal operating range |
| < 395 | < 3350 | **warn** — surface low-battery to user, prepare to shut down |
| < 383 | < 3050 | **force graceful shutdown** — save state, stop radios, deep sleep |

Below 3.0 V the ETA6098's own over-discharge protection is the last-resort safety net (cut-off ~2.7–2.8 V). Firmware must **never rely on it** — tripping the chip-level protection is ungraceful and shortens cell life.

### Charging indicator (CHG LED)

Driven by the ETA6098 `STAT` pin, **hardware-only**. ON while charging, OFF when complete or when USB-C is absent. The ESP32 cannot drive it; the ESP32 can only *infer* charging state by watching `raw` climb while USB-C is present.

## References

- [sesame-robot-bom](https://github.com/mikedewar/sesame-pet) (internal memory)
- Camera build history: [`../camera-build-history.md`](../camera-build-history.md)
- Full wiring topology: [`../wiring.md`](../wiring.md)
