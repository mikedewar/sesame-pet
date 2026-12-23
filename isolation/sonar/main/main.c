/* isolation/sonar — US-100 ultrasonic sensor on UART1, pins 43/44.
 *
 * The US-100 is in UART mode (back-of-module jumper ON): 9600 8N1,
 * trigger byte 0x55, response is 2 bytes MSB-first in millimetres.
 *
 * Pins chosen because they're the physical "UART" header on the
 * Waveshare ESP32-S3-CAM — IO43 = U0TXD pad, IO44 = U0RXD pad.
 * Logs travel via native USB-JTAG (sdkconfig.defaults), so UART0's
 * pins are free to be re-muxed onto UART1. Crossover:
 *   ESP GPIO43 (TX) -> US-100 pin 3 (RX)
 *   ESP GPIO44 (RX) -> US-100 pin 2 (TX)
 *
 * Output lines, one per ping:
 *   SONAR seq=<i> mm=<n>              - good read (0..4500)
 *   SONAR seq=<i> mm=TIMEOUT          - no bytes in 150 ms
 *   SONAR seq=<i> mm=SHORT bytes=<k>  - fewer than 2 bytes
 *   SONAR seq=<i> mm=OUT_OF_RANGE raw=<n>  - 0 or >4500
 */
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_err.h"

static const char *TAG = "iso_sonar";

#define SONAR_UART        UART_NUM_1
#define PIN_TX            GPIO_NUM_43   /* ESP TX -> US-100 RX (pin 3) */
#define PIN_RX            GPIO_NUM_44   /* ESP RX <- US-100 TX (pin 2) */
#define SONAR_BAUD        9600
#define PING_PERIOD_MS    100           /* 10 Hz */
#define RESP_TIMEOUT_MS   150           /* module responds in ~10-100 ms */
#define RESP_MAX_MM       4500          /* datasheet upper bound */

static int read_one_mm(void)
{
    uint8_t cmd = 0x55;
    uart_flush_input(SONAR_UART);
    uart_write_bytes(SONAR_UART, &cmd, 1);

    uint8_t buf[2] = {0, 0};
    int n = uart_read_bytes(SONAR_UART, buf, 2,
                            pdMS_TO_TICKS(RESP_TIMEOUT_MS));
    if (n < 0)  return -1;             /* driver error */
    if (n == 0) return -2;             /* timeout */
    if (n == 1) return -(100 + buf[0]); /* short; encode byte for debug */
    return ((int)buf[0] << 8) | buf[1];
}

void app_main(void)
{
    ESP_LOGI(TAG, "isolation sonar test: starting");
    ESP_LOGI(TAG, "UART1 @ %d baud, TX=GPIO%d RX=GPIO%d",
             SONAR_BAUD, PIN_TX, PIN_RX);

    uart_config_t cfg = {
        .baud_rate = SONAR_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(SONAR_UART, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(SONAR_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(SONAR_UART, PIN_TX, PIN_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    /* Let the US-100 settle after power-on. */
    vTaskDelay(pdMS_TO_TICKS(200));

    for (uint32_t i = 0; ; i++) {
        int r = read_one_mm();
        if (r >= 0) {
            if (r > 0 && r <= RESP_MAX_MM) {
                /* Clean, uniform-width line for easy reading & parsing.
                 * Example:  SONAR seq=00042 mm=0712 cm=71.2 */
                printf("SONAR seq=%05lu mm=%04d cm=%5.1f\n",
                       (unsigned long)i, r, r / 10.0f);
                fflush(stdout);
            } else {
                printf("SONAR seq=%05lu mm=OUT_OF_RANGE raw=%d\n",
                       (unsigned long)i, r);
                fflush(stdout);
            }
        } else if (r == -1) {
            printf("SONAR seq=%05lu mm=DRIVER_ERR\n", (unsigned long)i);
            fflush(stdout);
        } else if (r == -2) {
            printf("SONAR seq=%05lu mm=TIMEOUT\n", (unsigned long)i);
            fflush(stdout);
        } else {
            printf("SONAR seq=%05lu mm=SHORT byte0=0x%02x\n",
                   (unsigned long)i, (-r) - 100);
            fflush(stdout);
        }
        vTaskDelay(pdMS_TO_TICKS(PING_PERIOD_MS));
    }
}
