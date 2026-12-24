/* Battery-ADC isolation test, Wi-Fi edition.
 *
 * Same read as isolation/battery/ (CH32V003 reg 0x06 via bsp_get_io_expander_adc),
 * plus Wi-Fi + a tiny HTTP server so the board can be queried without USB.
 *
 * Endpoints (port 80):
 *   GET /         plain-text one-liner, latest sample + uptime
 *   GET /battery  JSON: {"seq", "uptime_ms", "raw", "mv_guess"}
 *   GET /log      JSON array of up to LOG_SIZE recent samples (newest last)
 *
 * The provisional mV guess uses the scale factor found in isolation/battery:
 * at Vbat=3400 mV we saw raw=~121, so ~28 mV/count through origin. This is
 * a single-point fit; trust the raw count, not the mV until we get point #2.
 *
 * Operating plan:
 *   1. Flash + plug in USB-C. Wait for "sta: got IPv4 ..." in serial.
 *   2. Hit http://<ip>/battery from the Pi.
 *   3. UNPLUG USB-C. The board stays alive on the LiPo via the ETA6098
 *      power-path; the ESP32 keeps talking to the AP; /battery keeps
 *      responding. That's the pass criterion: Wi-Fi survives USB loss
 *      and the raw count keeps updating.
 */

#include <inttypes.h>
#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "esp_http_server.h"
#include "nvs_flash.h"

#include "protocol_examples_common.h"
#include "bsp/esp-bsp.h"

static const char *TAG = "iso_bat_wifi";

/* ============================ ADC scale ============================ */

/* CH32V003 10-bit ADC. The register returns one stable count per read,
 * so we trust it as-is without averaging. */
#define ADC_FULL_SCALE   1023
#define ADC_VREF_MV      3300
/* Single-point fit from Vbat=3400 mV, raw=121: ~28.1 mV per count.
 * Replace with a 2-point fit (slope + intercept) once we have point #2. */
#define MV_PER_COUNT_X10  281   /* 28.1 mV/count scaled x10 for int math */

static int mv_guess(uint16_t raw)
{
    return (int)((uint32_t)raw * MV_PER_COUNT_X10 / 10);
}

/* ========================= Shared sample ring ========================= */

#define LOG_SIZE 120   /* 2 minutes @ 1 Hz */

typedef struct {
    uint32_t seq;
    int64_t  uptime_ms;
    uint16_t raw;
    int      mv;
} sample_t;

static sample_t  s_ring[LOG_SIZE];
static uint32_t  s_write = 0;         /* next slot to overwrite */
static uint32_t  s_count = 0;         /* saturates at LOG_SIZE */
static SemaphoreHandle_t s_lock;

static void push_sample(const sample_t *s)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_ring[s_write] = *s;
    s_write = (s_write + 1) % LOG_SIZE;
    if (s_count < LOG_SIZE) s_count++;
    xSemaphoreGive(s_lock);
}

static void get_latest(sample_t *out, uint32_t *total)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *total = s_count;
    if (s_count == 0) {
        memset(out, 0, sizeof(*out));
    } else {
        uint32_t last = (s_write + LOG_SIZE - 1) % LOG_SIZE;
        *out = s_ring[last];
    }
    xSemaphoreGive(s_lock);
}

/* ========================= Sampler task ========================= */

static void sampler_task(void *arg)
{
    (void)arg;
    uint32_t seq = 0;
    while (1) {
        uint16_t raw = bsp_get_io_expander_adc();
        sample_t s = {
            .seq = seq++,
            .uptime_ms = esp_timer_get_time() / 1000,
            .raw = raw,
            .mv = mv_guess(raw),
        };
        push_sample(&s);
        ESP_LOGI(TAG,
                 "bat seq=%" PRIu32 " t=%" PRId64 " raw=%u mv_guess=%d",
                 s.seq, s.uptime_ms, s.raw, s.mv);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ========================= HTTP handlers ========================= */

static esp_err_t root_get(httpd_req_t *req)
{
    sample_t s; uint32_t n;
    get_latest(&s, &n);
    char buf[160];
    int len = snprintf(buf, sizeof(buf),
        "sesame battery test\nseq=%" PRIu32 " uptime_ms=%" PRId64
        " raw=%u mv_guess=%d samples=%" PRIu32 "\n"
        "try /battery (json) or /log (last %d samples)\n",
        s.seq, s.uptime_ms, s.raw, s.mv, n, LOG_SIZE);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req, buf, len);
}

static esp_err_t battery_get(httpd_req_t *req)
{
    sample_t s; uint32_t n;
    get_latest(&s, &n);
    char buf[192];
    int len = snprintf(buf, sizeof(buf),
        "{\"seq\":%" PRIu32 ",\"uptime_ms\":%" PRId64
        ",\"raw\":%u,\"mv_guess\":%d,\"samples\":%" PRIu32 "}\n",
        s.seq, s.uptime_ms, s.raw, s.mv, n);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, len);
}

static esp_err_t log_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr_chunk(req, "[");

    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint32_t count = s_count;
    uint32_t first = (s_count < LOG_SIZE) ? 0
                     : s_write;  /* oldest when ring is full */
    for (uint32_t i = 0; i < count; i++) {
        uint32_t idx = (first + i) % LOG_SIZE;
        sample_t s = s_ring[idx];
        char chunk[128];
        int len = snprintf(chunk, sizeof(chunk),
            "%s{\"seq\":%" PRIu32 ",\"uptime_ms\":%" PRId64
            ",\"raw\":%u,\"mv_guess\":%d}",
            (i == 0) ? "" : ",",
            s.seq, s.uptime_ms, s.raw, s.mv);
        httpd_resp_send_chunk(req, chunk, len);
    }
    xSemaphoreGive(s_lock);

    httpd_resp_sendstr_chunk(req, "]\n");
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static httpd_handle_t start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;
    httpd_handle_t srv = NULL;
    ESP_ERROR_CHECK(httpd_start(&srv, &cfg));

    httpd_uri_t u_root    = { .uri="/",        .method=HTTP_GET, .handler=root_get    };
    httpd_uri_t u_battery = { .uri="/battery", .method=HTTP_GET, .handler=battery_get };
    httpd_uri_t u_log     = { .uri="/log",     .method=HTTP_GET, .handler=log_get     };
    httpd_register_uri_handler(srv, &u_root);
    httpd_register_uri_handler(srv, &u_battery);
    httpd_register_uri_handler(srv, &u_log);
    ESP_LOGI(TAG, "HTTP server up on :80  (/, /battery, /log)");
    return srv;
}

/* ============================ app_main ============================ */

void app_main(void)
{
    ESP_LOGI(TAG, "battery-wifi isolation test starting");

    s_lock = xSemaphoreCreateMutex();

    /* I2C + CH32V003 first so we have data even before Wi-Fi associates. */
    ESP_ERROR_CHECK(bsp_i2c_init());
    ESP_ERROR_CHECK(bsp_io_expander_init());
    ESP_LOGI(TAG, "I2C + CH32V003 up");

    xTaskCreate(sampler_task, "bat_sampler", 4096, NULL, 5, NULL);

    /* Wi-Fi via the same protocol_examples_common path the main firmware uses. */
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(example_connect());

    start_http();

    /* Idle. The sampler + HTTP server are now running. */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(60000));
        ESP_LOGI(TAG, "still alive, heap_free=%u",
                 (unsigned)esp_get_free_heap_size());
    }
}
