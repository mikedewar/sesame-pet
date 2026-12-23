# Power and boot on the Waveshare ESP32-S3-CAM-OV5640

Captured 2026-12-23 after an hour-long detour chasing symptoms that were
by design. If you're ever debugging "it won't boot from battery", read
this first.

## Hardware summary

- **ETA6098** = power-path IC that merges USB-C 5V, the on-board small
  LiPo (MX1.25), and the ESP32-S3's 3V3 rail.
- **PWR button** = tied to the ETA6098's ON pin. **Short press = on,
  long press (~2 s) = off.** This is the opposite of most "hold to
  wake" boards and is the single easiest way to lock yourself out.
- **Latch** = after a successful boot the ETA's ON pin is held high
  internally. If the ESP32 doesn't come up in time, the latch drops and
  PWR behaves momentary (power while held, nothing on release).
- **CHRG LED** = charger status. Steady = charging. **Cycling on/off =
  fault** (dead cell, open, or input sag — not "happy").
- **USER LED (red)** = on CH32V003 IO expander pin **P6**, NOT a direct
  ESP32 GPIO. `BSP_LED_RED = IO_EXPANDER_PIN_NUM_6` in the BSP header.
  Firmware that doesn't init the expander can't light it.

## The PWR-button lockout

If the board is in a weird state (previously long-pressed, or power-path
still latched off):

- Short tap of PWR does nothing.
- 2 s hold powers things only while held, drops on release.
- USB-C alone may enumerate as `/dev/ttyACM0` (USB-Serial/JTAG unit is
  always up) but the firmware never starts — no boot log, no app.

**Recovery, in order of least invasive:**

1. **Trigger an RTS reset from the host.** Any `esptool` call does this
   as part of its default connect. On the Pi:
   ```
   python -m esptool --chip esp32s3 -p /dev/ttyACM0 chip_id
   ```
   This cleanly reboots the chip without touching the ETA6098.
2. Only if that fails, pull both USB-C and LiPo, wait 30 s, LiPo first.

Do **not** keep mashing PWR — every long press restarts the problem.

## Battery testing procedure

- LiPo plugged in (MX1.25, polarity correct — red on BAT+).
- Boot on USB-C first, confirm USER LED blink + HTTP responding.
- **Hot-swap:** pull USB-C with LiPo still plugged. ETA6098 switches
  seamlessly; LED should keep blinking without missing a beat.
- Don't "power off then on" — you're re-introducing the PWR latch
  problem you just escaped.

## Liveness indicator

Any firmware that intends to run off-tether MUST drive the USER LED
itself. The red LED is not a boot indicator — it's a GPIO on the IO
expander and nothing lights it by default.

Minimal pattern (see `isolation/servo_wifi/main/main.c`):

```c
#include "esp_io_expander.h"

#define USER_LED_PIN IO_EXPANDER_PIN_NUM_6

static void user_led_task(void *arg) {
    esp_io_expander_handle_t ioe = bsp_get_io_expander_handle();
    esp_io_expander_set_dir(ioe, USER_LED_PIN, IO_EXPANDER_OUTPUT);
    int level = 0;
    while (1) {
        esp_io_expander_set_level(ioe, USER_LED_PIN, level);
        level = !level;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// in app_main, after bsp_i2c_init():
ESP_ERROR_CHECK(bsp_io_expander_init());
xTaskCreate(user_led_task, "user_led", 2048, NULL, 2, NULL);
```

A 1 Hz blink gives you "firmware is alive and FreeRTOS is scheduling"
at a glance, with no Pi in the loop.

## Debugging checklist when it won't boot

1. `ls /dev/ttyACM*` on the Pi with USB-C plugged. Device present =
   chip is powered (USB-Serial/JTAG enumerates even in ROM/download).
2. If device present but no boot log on the serial monitor, trigger
   an RTS reset via esptool. See "PWR-button lockout" above.
3. If CHRG cycling: meter the LiPo in isolation. Expect ~3.3-4.2 V.
4. Battery polarity: red on BAT+. Not standardised across MX1.25
   crimps, so verify with a meter the first time.
5. BOOT button stuck low at reset → ROM download mode, app never runs.
