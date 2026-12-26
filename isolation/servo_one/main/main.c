/* Minimal single-servo PCA9685 bring-up on channel 0.
 *
 * No WiFi, no HTTP. Boots, initialises the chip, then sweeps the servo
 * on channel 0 forever (90 -> 0 -> 90 -> 180 -> 90, 500ms between stops).
 *
 * Wiring:
 *   - One hobby servo plugged into PCA9685 output channel 0.
 *   - Buck + LiPo on the PCA9685 V+ / GND screw terminals.
 *   - I2C (SDA/SCL) from the ESP32-S3-CAM-OV5640 BSP bus to the PCA9685
 *     SDA/SCL pins (shared bus, address 0x40).
 *   - ESP32 on USB (for flashing + logs).
 *
 * If the servo doesn't move with this firmware, the problem is below
 * the firmware (wiring/power/chip).
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/i2c_master.h"

#include "bsp/esp-bsp.h"

static const char *TAG = "servo_one";

/* ---------------- PCA9685 --------------------------------------------- */

#define PCA9685_ADDR       0x40
#define PCA9685_GENCALL    0x00    /* General Call for SWRST */
#define REG_MODE1          0x00
#define REG_MODE2          0x01
#define REG_LED0_ON_L      0x06
#define REG_PRESCALE       0xFE
#define MODE1_RESTART      0x80
#define MODE1_AI           0x20
#define MODE1_SLEEP        0x10

#define SERVO_FREQ_HZ      50
#define PERIOD_US          20000
#define PWM_RESOLUTION     4096

#define PULSE_MIN_US       900
#define PULSE_MAX_US       2100

static const uint8_t CHANNELS[] = { 0, 1, 2, 3, 4, 5, 6, 7 };
static const size_t N_CHANNELS = sizeof(CHANNELS) / sizeof(CHANNELS[0]);

static i2c_master_dev_handle_t s_pca;

static esp_err_t pca_write8(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_pca, buf, sizeof(buf), 1000);
}

static esp_err_t pca_read8(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s_pca, &reg, 1, val, 1, 1000);
}

static esp_err_t pca_set_pwm_raw(uint8_t ch, uint16_t on, uint16_t off)
{
    uint8_t buf[5] = {
        (uint8_t)(REG_LED0_ON_L + 4 * ch),
        (uint8_t)(on & 0xFF),  (uint8_t)(on >> 8),
        (uint8_t)(off & 0xFF), (uint8_t)(off >> 8),
    };
    return i2c_master_transmit(s_pca, buf, sizeof(buf), 1000);
}

static uint16_t deg_to_ticks(int deg)
{
    if (deg < 0)   deg = 0;
    if (deg > 180) deg = 180;
    int us = PULSE_MIN_US + (deg * (PULSE_MAX_US - PULSE_MIN_US)) / 180;
    return (uint16_t)((us * PWM_RESOLUTION) / PERIOD_US);
}

static esp_err_t pca_init(void)
{
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (!bus) { ESP_LOGE(TAG, "no I2C bus handle"); return ESP_FAIL; }

    /* Match servo_wifi exactly: 400 kHz, no SWRST, wake with AI=1. */
    i2c_device_config_t devcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = PCA9685_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &devcfg, &s_pca));

    if (i2c_master_probe(bus, PCA9685_ADDR, 100) != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 not ACKing at 0x%02X", PCA9685_ADDR);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_ERROR_CHECK(pca_write8(REG_MODE1, MODE1_SLEEP));
    uint8_t prescale = (uint8_t)lroundf(25000000.0f / (4096.0f * (float)SERVO_FREQ_HZ)) - 1;
    ESP_ERROR_CHECK(pca_write8(REG_PRESCALE, prescale));
    ESP_ERROR_CHECK(pca_write8(REG_MODE1, MODE1_AI));    /* wake + auto-increment */
    vTaskDelay(pdMS_TO_TICKS(5));

    uint8_t m1 = 0, m2 = 0, pre = 0;
    pca_read8(REG_MODE1, &m1);
    pca_read8(REG_MODE2, &m2);
    pca_read8(REG_PRESCALE, &pre);
    ESP_LOGI(TAG, "PCA9685 up: MODE1=0x%02X MODE2=0x%02X PRESCALE=0x%02X (expect 0x20 / 0x04 / 0x79)",
             m1, m2, pre);

    return ESP_OK;
}

/* ---------------- app_main -------------------------------------------- */

void app_main(void)
{
    ESP_ERROR_CHECK(bsp_i2c_init());
    ESP_ERROR_CHECK(pca_init());

    const int points[] = { 90, 60, 90, 120 };
    const size_t n = sizeof(points) / sizeof(points[0]);

    ESP_LOGI(TAG, "sweeping channels 0..7 in order, forever");
    while (1) {
        /* Every full round, re-read MODE1/MODE2/PRESCALE three times to detect bus noise. */
        for (int rep = 0; rep < 3; rep++) {
            uint8_t m1=0, m2=0, pre=0;
            pca_read8(REG_MODE1, &m1);
            pca_read8(REG_MODE2, &m2);
            pca_read8(REG_PRESCALE, &pre);
            ESP_LOGI(TAG, "=== config read #%d: MODE1=0x%02X MODE2=0x%02X PRESCALE=0x%02X ===",
                     rep, m1, m2, pre);
        }

        for (size_t c = 0; c < N_CHANNELS; c++) {
            uint8_t ch = CHANNELS[c];
            ESP_LOGI(TAG, "--- channel %d ---", ch);
            for (size_t i = 0; i < n; i++) {
                uint16_t t = deg_to_ticks(points[i]);
                esp_err_t r = pca_set_pwm_raw(ch, 0, t);
                /* Read back LED<ch>_OFF_L/H to confirm the write landed. */
                uint8_t offL = 0, offH = 0;
                uint8_t base = (uint8_t)(REG_LED0_ON_L + 4 * ch);
                pca_read8(base + 2, &offL);
                pca_read8(base + 3, &offH);
                uint16_t read_off = ((uint16_t)offH << 8) | offL;
                ESP_LOGI(TAG, "ch %d <- %d deg (ticks=%d) r=%s  readback=%d %s",
                         ch, points[i], t, esp_err_to_name(r), read_off,
                         read_off == t ? "OK" : "MISMATCH");
                vTaskDelay(pdMS_TO_TICKS(500));
            }
        }
    }
}
