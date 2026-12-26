/* Sesame-pet servo-over-WiFi test harness.
 *
 * Same PCA9685/servo driver as isolation/servo_repl, but:
 *   - no interactive serial REPL — control is via HTTP
 *   - the full pose/gait library from the original Sesame firmware is
 *     ported in sequences.c (REST STAND WAVE DANCE SWIM POINT PUSHUP
 *     BOW CUTE FREAKY WORM SHAKE SHRUG DEAD CRAB WALK WALK_BACK
 *     TURN_LEFT TURN_RIGHT)
 *
 * Endpoints (port 80):
 *   GET /                 one-line status (motion, uptime, IP)
 *   GET /list             JSON array of logical/physical channels + angles
 *   GET /servo?ch=N&deg=A direct write to logical channel 0..7 (R1 R2 L1
 *                         L2 R4 R3 L3 L4) at angle 0..180
 *   GET /pose?name=NAME   run a pose or kick off a gait. Gaits run until
 *                         another /pose or /stop is issued
 *   GET /stop             return to idle (next pressing_check in a gait
 *                         loop bails out and runs STAND)
 *   GET /gait_delay?ms=N  override frame delay for WALK/TURN gaits
 *
 * Operating plan:
 *   1. Flash and open the serial monitor until "sta: got IPv4 ..." prints.
 *   2. Issue control commands from the Pi with curl, e.g.
 *        curl 'http://<ip>/pose?name=stand'
 *        curl 'http://<ip>/pose?name=forward'
 *        curl 'http://<ip>/stop'
 *   3. Unplug USB. Sesame stays alive on the LiPo and keeps answering HTTP.
 */

#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "driver/i2c_master.h"

#include "protocol_examples_common.h"
#include "bsp/esp-bsp.h"
#include "esp_io_expander.h"

#include "sequences.h"

static const char *TAG = "servo_wifi";

/* USER LED (red) lives on CH32V003 IO expander pin P6 — see BSP header
 * esp32_s3_cam_ovxxxx.h where BSP_LED_RED = IO_EXPANDER_PIN_NUM_6. The
 * blink task gives an off-tether "firmware is alive" signal once USB
 * is unplugged. */
#define USER_LED_PIN IO_EXPANDER_PIN_NUM_6

static void user_led_task(void *arg)
{
    esp_io_expander_handle_t ioe = bsp_get_io_expander_handle();
    if (!ioe) {
        ESP_LOGW(TAG, "io expander handle null; user LED disabled");
        vTaskDelete(NULL);
        return;
    }
    esp_err_t err = esp_io_expander_set_dir(ioe, USER_LED_PIN, IO_EXPANDER_OUTPUT);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "set_dir P6 failed: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }
    int level = 0;
    while (1) {
        esp_io_expander_set_level(ioe, USER_LED_PIN, level);
        level = !level;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* ================= PCA9685 =============================================== */

#define PCA9685_ADDR        0x40
#define PCA9685_MODE1       0x00
#define PCA9685_PRESCALE    0xFE
#define PCA9685_LED0_ON_L   0x06

#define SERVO_FREQ_HZ       50
#define PERIOD_US           20000
#define PWM_RESOLUTION      4096

#define PULSE_MIN_US        732
#define PULSE_MAX_US        2929

#define NUM_PCA_CHANNELS    16
#define INTER_SERVO_STAG_MS 20

/* Logical ServoName (from the original Sesame firmware) → physical PCA9685
 * channel on *this* robot, derived from docs/wiring.md.
 *   Logical 0 R1 = front-right shoulder → physical 13
 *   Logical 1 R2 = back-right  shoulder → physical  9
 *   Logical 2 L1 = front-left  shoulder → physical 15
 *   Logical 3 L2 = back-left   shoulder → physical 11
 *   Logical 4 R4 = back-right  knee     → physical  8
 *   Logical 5 R3 = front-right knee     → physical 12
 *   Logical 6 L3 = front-left  knee     → physical 14
 *   Logical 7 L4 = back-left   knee     → physical 10
 */
static const uint8_t s_logical_to_physical[SESAME_SERVO_COUNT] = {
     0,  1,  2,  3,  4,  5,  6,  7,
};

static const char *const s_logical_name[SESAME_SERVO_COUNT] = {
    "R1", "R2", "L1", "L2", "R4", "R3", "L3", "L4",
};

static i2c_master_dev_handle_t s_pca;
static int s_physical_pos_deg[NUM_PCA_CHANNELS];
static SemaphoreHandle_t s_pca_mutex;

static uint16_t deg_to_ticks(int deg)
{
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    int us = PULSE_MIN_US + (deg * (PULSE_MAX_US - PULSE_MIN_US)) / 180;
    return (uint16_t)((us * PWM_RESOLUTION) / PERIOD_US);
}

static esp_err_t pca_write8(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_pca, buf, sizeof(buf), 1000);
}

static esp_err_t pca_set_pwm(uint8_t ch, uint16_t on, uint16_t off)
{
    uint8_t buf[5] = {
        (uint8_t)(PCA9685_LED0_ON_L + 4 * ch),
        (uint8_t)(on & 0xFF),
        (uint8_t)(on >> 8),
        (uint8_t)(off & 0xFF),
        (uint8_t)(off >> 8),
    };
    return i2c_master_transmit(s_pca, buf, sizeof(buf), 1000);
}

static esp_err_t pca_init(void)
{
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (!bus) { ESP_LOGE(TAG, "no I2C bus handle"); return ESP_FAIL; }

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

    ESP_ERROR_CHECK(pca_write8(PCA9685_MODE1, 0x10));  /* sleep */
    uint8_t prescale = (uint8_t)lroundf(25000000.0f / (4096.0f * (float)SERVO_FREQ_HZ)) - 1;
    ESP_ERROR_CHECK(pca_write8(PCA9685_PRESCALE, prescale));
    ESP_ERROR_CHECK(pca_write8(PCA9685_MODE1, 0x20));  /* wake + auto-inc */
    vTaskDelay(pdMS_TO_TICKS(5));
    return ESP_OK;
}

/* ================= setServoAngle / delayWithFace (sequences.h hooks) ===== */

void setServoAngle(uint8_t logical_ch, int angle)
{
    if (logical_ch >= SESAME_SERVO_COUNT) return;
    uint8_t phys = s_logical_to_physical[logical_ch];
    if (xSemaphoreTake(s_pca_mutex, portMAX_DELAY) == pdTRUE) {
        pca_set_pwm(phys, 0, deg_to_ticks(angle));
        s_physical_pos_deg[phys] = angle < 0 ? 0 : (angle > 180 ? 180 : angle);
        xSemaphoreGive(s_pca_mutex);
    }
}

void delayWithFace(uint32_t ms)
{
    /* No face animation here (no screen); plain delay. The cooperative
     * cancel is checked by pressing_check() between frames, so this is
     * only the inter-frame sleep. */
    if (!ms) return;
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/* ================= Motion worker task ==================================== */

static SemaphoreHandle_t s_motion_wake;

static void motion_task(void *arg)
{
    (void)arg;
    int running = MOTION_IDLE;

    while (1) {
        /* If nothing to do, wait for a wake-up. */
        if (g_current_motion == MOTION_IDLE) {
            xSemaphoreTake(s_motion_wake, portMAX_DELAY);
            continue;
        }
        int m = g_current_motion;
        running = m;
        ESP_LOGI(TAG, "motion start: %s", sesame_motion_names[m]);
        sesame_run_motion(m);
        ESP_LOGI(TAG, "motion end:   %s", sesame_motion_names[m]);
        /* If no-one asked for something new, drop back to idle. */
        if (g_current_motion == running) g_current_motion = MOTION_IDLE;
        (void)running;
    }
}

static void motion_set(int new_motion)
{
    g_current_motion = new_motion;
    xSemaphoreGive(s_motion_wake);
}

/* ================= HTTP handlers ========================================= */

static esp_err_t send_text(httpd_req_t *req, int code, const char *body)
{
    httpd_resp_set_status(req,
        code == 200 ? "200 OK" :
        code == 400 ? "400 Bad Request" :
        code == 404 ? "404 Not Found" :
        code == 409 ? "409 Conflict" : "500 Internal Server Error");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, body);
}

static bool query_arg(httpd_req_t *req, const char *key, char *out, size_t outsz)
{
    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen == 0 || qlen + 1 > 512) return false;
    char q[512];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
    if (httpd_query_key_value(q, key, out, outsz) != ESP_OK) return false;
    return true;
}

static esp_err_t h_root(httpd_req_t *req)
{
    char body[128];
    int m = g_current_motion;
    snprintf(body, sizeof(body),
             "sesame servo_wifi\nmotion=%s\nuptime_ms=%lld\n",
             sesame_motion_names[m < 0 || m >= MOTION_COUNT ? 0 : m],
             esp_timer_get_time() / 1000);
    return send_text(req, 200, body);
}

static esp_err_t h_list(httpd_req_t *req)
{
    char body[512];
    int off = 0;
    off += snprintf(body + off, sizeof(body) - off, "[");
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) {
        uint8_t phys = s_logical_to_physical[i];
        off += snprintf(body + off, sizeof(body) - off,
            "%s{\"logical\":%d,\"name\":\"%s\",\"phys\":%u,\"deg\":%d}",
            i ? "," : "", i, s_logical_name[i], phys, s_physical_pos_deg[phys]);
    }
    off += snprintf(body + off, sizeof(body) - off, "]\n");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t h_servo(httpd_req_t *req)
{
    char v[16];
    if (!query_arg(req, "ch", v, sizeof(v))) return send_text(req, 400, "need ch\n");
    int ch = atoi(v);
    if (!query_arg(req, "deg", v, sizeof(v))) return send_text(req, 400, "need deg\n");
    int deg = atoi(v);
    if (ch < 0 || ch >= SESAME_SERVO_COUNT) return send_text(req, 400, "ch out of range (0..7)\n");
    setServoAngle((uint8_t)ch, deg);
    char body[96];
    snprintf(body, sizeof(body), "%s (logical %d, phys %u) <- %d deg\n",
             s_logical_name[ch], ch, s_logical_to_physical[ch], deg);
    return send_text(req, 200, body);
}

static esp_err_t h_pose(httpd_req_t *req)
{
    char name[32];
    if (!query_arg(req, "name", name, sizeof(name))) return send_text(req, 400, "need name\n");
    int m = sesame_motion_from_name(name);
    if (m < 0) return send_text(req, 404, "unknown pose/gait\n");
    motion_set(m);
    char body[64];
    snprintf(body, sizeof(body), "started %s\n", sesame_motion_names[m]);
    return send_text(req, 200, body);
}

static esp_err_t h_stop(httpd_req_t *req)
{
    motion_set(MOTION_IDLE);
    return send_text(req, 200, "stopping\n");
}

static esp_err_t h_gait_delay(httpd_req_t *req)
{
    char v[16];
    if (!query_arg(req, "ms", v, sizeof(v))) return send_text(req, 400, "need ms\n");
    int ms = atoi(v);
    if (ms < 10)   ms = 10;
    if (ms > 2000) ms = 2000;
    g_frame_delay_ms = ms;
    char body[48];
    snprintf(body, sizeof(body), "gait_delay=%d ms\n", ms);
    return send_text(req, 200, body);
}

static httpd_handle_t start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 12;
    cfg.lru_purge_enable = true;
    httpd_handle_t s = NULL;
    if (httpd_start(&s, &cfg) != ESP_OK) return NULL;

    static const httpd_uri_t uris[] = {
        { .uri = "/",           .method = HTTP_GET, .handler = h_root },
        { .uri = "/list",       .method = HTTP_GET, .handler = h_list },
        { .uri = "/servo",      .method = HTTP_GET, .handler = h_servo },
        { .uri = "/pose",       .method = HTTP_GET, .handler = h_pose },
        { .uri = "/stop",       .method = HTTP_GET, .handler = h_stop },
        { .uri = "/gait_delay", .method = HTTP_GET, .handler = h_gait_delay },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(s, &uris[i]);
    }
    return s;
}

/* ================= app_main ============================================== */

void app_main(void)
{
    ESP_LOGI(TAG, "servo_wifi harness starting");

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    ESP_ERROR_CHECK(bsp_i2c_init());
    ESP_ERROR_CHECK(bsp_io_expander_init());

    xTaskCreate(user_led_task, "user_led", 2048, NULL, 2, NULL);

    s_pca_mutex = xSemaphoreCreateMutex();
    s_motion_wake = xSemaphoreCreateBinary();
    ESP_ERROR_CHECK(pca_init());
    for (int ch = 0; ch < NUM_PCA_CHANNELS; ch++) s_physical_pos_deg[ch] = 90;

    xTaskCreate(motion_task, "motion", 6144, NULL, 5, NULL);

    ESP_ERROR_CHECK(example_connect());

    httpd_handle_t http = start_http();
    if (!http) ESP_LOGE(TAG, "HTTP server did not start");
    else       ESP_LOGI(TAG, "HTTP server listening on :80");

    ESP_LOGI(TAG, "ready. try:  curl http://<ip>/pose?name=stand");
}
