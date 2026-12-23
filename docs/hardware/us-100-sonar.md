# US-100 ultrasonic sonar

Short-range distance sensor for sesame-pet. Replaces the HC-SR04 that most robot-pet projects reach for first: same role, better behaviour at 3.3 V, and a clean UART mode that doesn't eat two GPIOs for a pulse-width measurement.

## Why this one, not HC-SR04

- **3.3 V native.** HC-SR04 is 5 V-only on both VCC *and* the echo pin; the echo-line level-shifter trap has killed many a first-timer's ESP board. US-100 runs from 2.4–5.5 V and its logic pins are 3.3 V tolerant.
- **UART mode.** A single jumper on the back converts it from HC-SR04-style trigger/echo pulses to a tidy 2-byte response over UART. This matters because:
  - Trigger/echo pulse-timing costs an interrupt handler + microsecond accuracy; UART is just two bytes on a hardware port.
  - On the ESP32-S3 side, we're already short on GPIOs after the DVP camera.
- **Temperature compensation.** US-100 reports distance already corrected for ambient temperature (it has an on-board thermistor). HC-SR04 gives raw time-of-flight and you have to apply the ~0.6 m/s per °C correction yourself. For a pet robot living indoors the difference is small; it's just one less thing to get wrong.
- **~2–450 cm range**, vs HC-SR04's ~2–400 cm. Not a big deal.

## Pinout (5-pin header)

| Pin | Name | Notes |
|-----|------|-------|
| 1   | VCC  | 2.4–5.5 V, typical 100 mA peak during ping |
| 2   | TRIG / TX | **TRIG** in pulse mode; **TX from module** in UART mode |
| 3   | ECHO / RX | **ECHO** in pulse mode; **RX into module** in UART mode |
| 4   | GND  | Common ground |
| 5   | GND  | Second GND, usually tied to pin 4 |

Pin 1 is the one marked by a square pad or a dot on the silkscreen. Different vendors flip the label order — meter it if in doubt.

## The mode-select jumper

On the back of the board, next to pin 1, is a two-pin header or a solder bridge labelled something like `UART / Pulse`.

- **Jumper OFF (no shunt, bridge open):** HC-SR04 compatibility mode. Standard 10 µs TRIG pulse, HIGH on ECHO proportional to distance.
- **Jumper ON (shunt in place, or bridge closed):** UART mode. **This is what sesame-pet uses.**

Set this once at the bench before you mount the sensor. If the robot's silent, this is the first thing to check.

## UART protocol (jumper ON)

- **9600 baud, 8 N 1, 3.3 V logic levels.**
- **Trigger byte:** `0x55`.
- **Response:** 2 bytes, MSB first, distance in **millimetres**.
  - `distance_mm = (byte0 << 8) | byte1`
- **Also supported:** send `0x50` to read a 1-byte temperature in °C offset by 45 (raw − 45 = actual °C). Useful once; the module uses it internally.

Response arrives ~ 10–100 ms after the trigger depending on target distance. Targets closer than ~2 cm or farther than ~4.5 m return a nonsense or zero reading.

## Wiring (sesame-pet, verified 2026-12-23)

Plug straight into the Waveshare **UART header** on the board (4-pin PH2.0 socket
labelled `GND / 3V3 / TXD / RXD`). The socket exposes the ESP32-S3's UART0 pads
(IO43/IO44); on this board the ESP log path is routed to native USB-serial-JTAG
instead, so these pins are free to re-mux as a general UART.

| Waveshare socket | Wire colour | ESP32-S3 GPIO | US-100 pin |
|------------------|-------------|---------------|------------|
| 3V3              | red         | –             | VCC (pin 1) |
| TXD              | blue        | GPIO 43 (TX)  | RX  (pin 3, into module) |
| RXD              | yellow      | GPIO 44 (RX)  | TX  (pin 2, out of module) |
| GND              | black       | –             | GND (pin 4) |

Crossover is RX→TX and TX→RX, as always. Backwards wiring won't damage anything
(3.3 V on both sides) — it'll just read nothing.

Driver setup (ESP-IDF):

```c
uart_driver_install(UART_NUM_1, 256, 0, 0, NULL, 0);
uart_param_config(UART_NUM_1, &cfg);          // 9600 8N1
uart_set_pin(UART_NUM_1, GPIO_NUM_43, GPIO_NUM_44,
             UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
```

Needs `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y` in sdkconfig so UART0 isn't holding
IO43/44 for the console. The working isolation test lives at
[`isolation/sonar/`](../../isolation/sonar/).

**Earlier "GPIO 1/2 or 15/16" guesses are wrong** — GPIO 1 is `BSP_LCD_DATA0`,
GPIO 15 is a button, GPIO 16 is `BSP_SD_CLK` in the Waveshare BSP.

## Minimal read code sketch

```c
static int us100_read_mm(void) {
    uint8_t cmd = 0x55;
    uart_write_bytes(UART_NUM_1, &cmd, 1);
    uint8_t buf[2];
    int n = uart_read_bytes(UART_NUM_1, buf, 2, pdMS_TO_TICKS(150));
    if (n != 2) return -1;
    return (buf[0] << 8) | buf[1];
}
```

Call this at ~10 Hz. The module is quiet between pings — no spam.

## Mounting

- Point the two silver cans **forwards**, not up or sideways. The cone is ~15° half-angle.
- Keep it at least 2 cm clear of any surface (close-in ringing fools the receiver).
- Mount **below** the servo cluster if you can — servo PWM 20 ms periods don't crosstalk acoustically with 40 kHz ultrasound, but mechanical vibration from a running servo can chatter the sensor's capsules at close range.

## Known gotchas

- **Dust on the cans.** A fluffy ball of carpet dust detunes the resonators; readings drift noisy. Blow it clean every few months.
- **Soft targets.** Fabric, foam, hair — all absorb ultrasound. The sensor will under-report distance (or return zero) when the pet points at Mike's jumper.
- **Parallel sensors.** If a second US-100 is ever added, ping them in sequence not simultaneously; 40 kHz carriers cross-talk.
- **5 V vs 3.3 V on VCC.** Both work but current draw is lower at 3.3 V and timing is identical. Use the same 3.3 V rail as the ESP32.

## References

- Full wiring topology: [`../wiring.md`](../wiring.md)
- ESP32 pin blacklist: [`esp32-s3-cam.md`](esp32-s3-cam.md)
