# Wiring

Final v2 topology, 2026-12-15 (not yet soldered).

## Power

- **Logic rail:** single 3.7V 1200mAh LiPo → ESP32-S3-CAM-OV5640 MX1.25 battery header **only**. No 7.4V→5V→USB-C path; the board's ETA6098 charger accepts 4.5–5.5V typical, abs-max 6.27V, so feeding 5V from the LM2596 to USB-C is also acceptable as a fallback but the LiPo path is cleaner.
- **Servo rail:** 7.4V Bambu pack → KCD1 master switch → LM2596 buck (set trimpot to ~5.0V *before* wiring) → PCA9685 V+.
- **PCA9685 VCC (logic):** 3.3V from the ESP32-S3 (do **NOT** bridge V+ and VCC — they're isolated by design).
- **Common ground:** pack-neg / buck-GND / PCA9685-GND / ESP32-GND all tied. Otherwise servos twitch and I²C dies.

### Battery polarity warning

Molex PicoBlade (the PiHut LiPo) and Waveshare's MX1.25 header are mechanically mate-compatible — **but polarity is not standardised across vendors**. Always meter the battery wires AND the board's BAT+/BAT− silkscreen before plugging in. A reversed LiPo kills the ETA6098 in under a second and may vent the cell. To swap polarity: pop the PicoBlade crimps out with a jeweller's screwdriver (push the retention tab, slide the contact back), swap, re-seat. No soldering.

JST-GH is a *different* 1.25mm connector and does **not** mate — don't confuse it with PicoBlade/MX1.25.

### Runtime estimate (LiPo alone)

- 800mAh: 1.5–2h
- 1200mAh: 2.5–3h

## I²C (shared bus)

| Signal | GPIO |
|--------|-----:|
| SDA    | 7    |
| SCL    | 8    |

Devices on the bus:

| Device              | Addr          | Notes                                    |
|---------------------|---------------|------------------------------------------|
| OV5640 camera       | 0x3C / 0x3D   | On-board DVP camera                       |
| CH32V003 IO expander| (board-level) | Gates camera power (`bsp_io_expander_init`) |
| PCA9685 servo PWM   | 0x40          | 16-ch, 12-bit, ~100Hz                    |

No extra pull-ups — the OV5640 breakout already has them.

## Camera (DVP)

Pin map (from the Waveshare BSP, verified working with `esp32-camera` v2.2.0):

| Signal | GPIO                         |
|--------|------------------------------|
| XCLK   | 38                           |
| PCLK   | 41                           |
| VSYNC  | 17                           |
| HREF   | 18                           |
| D0–D7  | 45, 47, 48, 46, 42, 40, 39, 21 |
| SCCB   | shared I²C (GPIO 7/8)        |

Important: `bsp_io_expander_init()` must be called at boot — the shipped Waveshare examples **declare** it in `main.c` but never **call** it, so the CH32V003 never powers the OV5640. Inject it via a weak hook if using the Espressif example tree as a base.

## Mic (I²S codec)

Opened via `bsp_audio_codec_microphone_init()` from the Waveshare BSP. Codec exposes 4 I²S channels at 16-bit PCM, default feed path used by `esp-sr`. Gain starts at 42.0 dB.

Pin assignments owned by the BSP — treat them as opaque, consume via `esp_codec_dev_*`.

## Sonar (US-100)

UART mode (jumper **ON** for 9600 8N1). 3.3V native, no level shifter needed.
Verified working 2026-12-23 at ~70 cm with 50/50 plausible reads.

Use the **physical "UART" header** on the board. It's the UART0 pads (U0TXD/U0RXD)
brought out to a 4-pin PH2.0 socket — GND, 3V3, TXD, RXD. Safe to re-purpose for
the sonar because the ESP console goes out via native USB-serial-JTAG
(`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`), so UART0's pins are free to re-mux onto
`UART_NUM_1`.

| Signal             | ESP32-S3 GPIO | Waveshare socket |
|--------------------|---------------|------------------|
| US-100 TX → ESP RX | GPIO 44       | RXD (yellow)     |
| US-100 RX → ESP TX | GPIO 43       | TXD (blue)       |
| 3V3                | –             | 3V3 (red)        |
| GND                | –             | GND (black)      |

Protocol: send `0x55`, read 2 bytes = distance in mm, temperature-compensated.

**Do not use the earlier "GPIO 1/2 or 15/16" guess** — GPIO 1 is `BSP_LCD_DATA0`,
GPIO 15 is a button, GPIO 16 is `BSP_SD_CLK`, all claimed by the Waveshare BSP.

## Servo channels (PCA9685)

Canonical mapping, starting from channel 0 (closest to the I²C/power input side of the board). Each servo is marked on its cable: `L`/`R` for side, `1`/`2` for front/back shoulder, `3`/`4` for front/back knee.

| Ch | Servo mark | Joint                 |
|---:|------------|-----------------------|
|  0 | L1         | Front-left shoulder   |
|  1 | L3         | Front-left knee       |
|  2 | R1         | Front-right shoulder  |
|  3 | R3         | Front-right knee      |
|  4 | L2         | Back-left shoulder    |
|  5 | L4         | Back-left knee        |
|  6 | R2         | Back-right shoulder   |
|  7 | R4         | Back-right knee       |

Channels 8–15 are free (reserved for eyes/neck/tail/future).

Each 3-pin header is **GND – V+ – Signal**, with GND nearest the board edge and signal nearest the chip.

Indexing in code: `channel = leg*2 + joint`, where `leg ∈ {FL=0, FR=1, BL=2, BR=3}` and `joint ∈ {hip=0, knee=1}` — pairs each leg on adjacent channels so a leg's two wires stay together.

## Pin blacklist (for the S3 variant on this board)

- 43, 44 — USB-serial console (don't use for anything else)
- DVP camera pins (see above)
- Strapping pins (0, 3, 45, 46) — avoid for inputs that are hot at boot
- I²C: 7 (SDA), 8 (SCL) — reserved for shared bus
