/* Battery-ADC isolation test.
 *
 * The ESP32-S3-CAM-OV5640 wires the battery voltage into the CH32V003
 * IO expander's ADC (see BSP header: BSP_BATTERY_VOLTAGE = GPIO_NUM_NC,
 * "Connected via IO expander ADC"). The main firmware never reads it.
 *
 * This test:
 *   - brings up only the shared I2C bus + the CH32V003 driver
 *   - polls `bsp_get_io_expander_adc()` once per second
 *   - logs raw count (0..1023) plus a provisional mV estimate assuming
 *     the CH32V003 runs off 3.3V with a 1:2 external divider (full
 *     4.2V LiPo → ~2.1V → ~651 counts). The real scale factor is
 *     unknown until we calibrate against known voltages.
 *
 * Expected shape of the data:
 *   - with USB-C plugged in AND the LiPo plugged in: reads ≈ the
 *     higher of (battery while charging, VSYS from the charger)
 *   - on battery alone: raw count should drift down over time as the
 *     cell discharges; should jump up if USB-C is reconnected
 *
 * Pass criteria for the human:
 *   - "bat raw=..." lines appear every second
 *   - raw count is non-zero and stable (±a few counts) at rest
 *   - unplug USB-C → raw count changes visibly (either direction is fine)
 */

#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "bsp/esp-bsp.h"

static const char *TAG = "iso_bat";

/* Provisional conversion. CH32V003 ADC is 10-bit (0..1023). Reference
 * voltage is almost certainly 3.3V (the board's logic rail). Whether
 * there's a resistor divider on the BAT line is undocumented — if
 * there's a 1:2 divider, full scale = 6.6V at the pin, so a 4.2V LiPo
 * reads ~651 counts. If there's no divider, a 4.2V LiPo saturates the
 * ADC (full scale 3.3V → the CH32V003 pin would over-voltage, which
 * means a divider is almost certainly present).
 *
 * Treat the mv_guess print as a sanity check only. Calibrate with a
 * bench PSU or voltmeter before trusting any number. */
#define ADC_FULL_SCALE   1023
#define ADC_VREF_MV      3300
#define ADC_DIV_NUM      2      /* assume 1:2 external divider */
#define ADC_DIV_DEN      1

static int mv_guess(uint16_t raw)
{
    /* mV at the battery = raw / 1023 * Vref * (num/den). */
    uint32_t v_pin_mv = ((uint32_t)raw * ADC_VREF_MV) / ADC_FULL_SCALE;
    return (int)((v_pin_mv * ADC_DIV_NUM) / ADC_DIV_DEN);
}

void app_main(void)
{
    ESP_LOGI(TAG, "battery isolation test starting");

    /* bsp_i2c_init() brings up the shared I2C bus; bsp_io_expander_init
     * attaches the CH32V003 driver on top of it. Both are idempotent. */
    ESP_ERROR_CHECK(bsp_i2c_init());
    ESP_ERROR_CHECK(bsp_io_expander_init());
    ESP_LOGI(TAG, "I2C + CH32V003 up");

    uint32_t seq = 0;
    int64_t t0 = esp_timer_get_time();

    while (1) {
        uint16_t raw = bsp_get_io_expander_adc();
        int64_t  now = esp_timer_get_time();
        int      mv  = mv_guess(raw);

        ESP_LOGI(TAG,
                 "bat seq=%" PRIu32 " t=%" PRId64 " raw=%u mv_guess=%d",
                 seq, (now - t0) / 1000, raw, mv);
        seq++;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
