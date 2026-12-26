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

Canonical mapping, **updated 2026-12-26**: servos are on PCA9685 channels **0–7** (not 15..8 as previously documented). The eight outputs carry the robot's joints in logical order `R1 R2 L1 L2 R4 R3 L3 L4`.

Each servo is marked on its cable: `L`/`R` for side, `1`/`2` for front/back shoulder, `3`/`4` for front/back knee.

| Ch | Servo mark | Joint                 |
|---:|------------|-----------------------|
|   0 | R1        | Front-right shoulder  |
|   1 | R2        | Back-right shoulder   |
|   2 | L1        | Front-left shoulder   |
|   3 | L2        | Back-left shoulder    |
|   4 | R4        | Back-right knee       |
|   5 | R3        | Front-right knee      |
|   6 | L3        | Front-left knee       |
|   7 | L4        | Back-left knee        |

Channels 8–15 are free (reserved for eyes/neck/tail/future).

Each 3-pin header is **GND – V+ – Signal**, with GND nearest the board edge and signal nearest the chip.

### PCA9685 init — AI=1 is mandatory (2026-12-26)

The wake sequence after prescale must set **MODE1 = 0x20** (clear SLEEP + set AI, the auto-increment bit). Writing `0x00` leaves AI off; a 5-byte LED-register burst `[reg, ONL, ONH, OFFL, OFFH]` then collapses into four overwrites of LED*_ON_L and the servo never moves, even though every I²C transmit returns ACK. See `isolation/servo_one/` for the reference minimal sequence.

RESTART is not required for a fresh wake — datasheet §7.3.1.1 says it is only needed to resume PWM state after a prior sleep.

### Knee direction convention (measured on real hardware, 2026-12-23)

The four knee servos do **not** all turn the same way for the same angle command — half are mirrored. This matches the original Sesame firmware's STAND pose (`movement-sequences.h`), where R3/L4 stand at 180° and L3/R4 stand at 0°. Measured on this robot at the bench:

- `n R3 170` and `n L4 170` → fold the knee under the body (stand).
- `n L3 10`  and `n R4 10`  → fold the knee under the body (stand). These two are the mirrored pair.
- The four-knee STAND pose that physically holds Sesame upright is therefore **L3=10, R3=170, L4=170, R4=10** with all shoulders at 90°.

Any firmware that moves the knees symmetrically (sit, stand, wave, walk) must apply the mirroring in software — a single "knee angle" parameter has to be sent as `angle` to R3/L4 and `180-angle` to L3/R4, or vice versa. Original firmware handles this implicitly because STAND is written out joint-by-joint; our code must do it explicitly in whatever leg-pose abstraction we build.

### Shoulder direction convention (measured on real hardware, 2026-12-23)

Measured by lifting each foot ~20° off the ground (knee away from stand) and swinging the shoulder 90 → 60 → 120 → 90. Result: **for all four shoulders, decreasing angle = forward, increasing angle = backward**. No mirroring on the shoulders, unlike the knees.

- L1 (front-left shoulder):  `<90` = forward,  `>90` = backward
- R1 (front-right shoulder): `<90` = forward,  `>90` = backward
- L2 (back-left shoulder):   `<90` = forward,  `>90` = backward
- R2 (back-right shoulder):  `<90` = forward,  `>90` = backward

This matches the original Sesame firmware's STAND pose semantics without surprise: the stock pose has R1=135, L1=45, R2=45, L2=135 — i.e. the hips are all splayed *outwards* from 90° (R1/L2 "up-and-out-back", R2/L1 "up-and-out-front"), which is a stationary neutral. The sign convention for walking is what we just measured: subtract to swing forward, add to swing backward, for every shoulder.

Firmware note: shoulders do **not** need mirroring in a leg-pose abstraction. A single "shoulder forward offset" parameter `f` can be applied as `90 - f` to all four shoulders uniformly.

## Pin blacklist (for the S3 variant on this board)

- 43, 44 — USB-serial console (don't use for anything else)
- DVP camera pins (see above)
- Strapping pins (0, 3, 45, 46) — avoid for inputs that are hot at boot
- I²C: 7 (SDA), 8 (SCL) — reserved for shared bus
