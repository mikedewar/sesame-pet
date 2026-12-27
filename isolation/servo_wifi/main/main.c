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

/* Moved off 0x40 (ES7210 codec address collision on this BSP) by bridging A5
 * on the Waveshare PCA9685 breakout — see memory pca9685-off-0x40. */
#define PCA9685_ADDR        0x60
#define PCA9685_MODE1       0x00
#define PCA9685_MODE2       0x01
#define PCA9685_PRESCALE    0xFE
#define PCA9685_LED0_ON_L   0x06
#define PCA9685_LED0_OFF_H  0x09
#define PCA9685_ALL_CALL    0x05  /* general-call reset target (ignored by addr; see swrst) */

#define SERVO_FREQ_HZ       50
#define PERIOD_US           20000
#define PWM_RESOLUTION      4096

#define PULSE_MIN_US        732
#define PULSE_MAX_US        2929

#define NUM_PCA_CHANNELS    16
#define INTER_SERVO_STAG_MS 20

/* Logical ServoName (from the original Sesame firmware) → physical PCA9685
 * channel on *this* robot. Identity mapping — see docs/wiring.md. */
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
    esp_err_t r = i2c_master_transmit(s_pca, buf, sizeof(buf), 1000);
    ESP_LOGI(TAG, "[PCA-W] reg=0x%02X val=0x%02X rc=%s",
             reg, val, esp_err_to_name(r));
    return r;
}

static esp_err_t pca_read8(uint8_t reg, uint8_t *out)
{
    esp_err_t r = i2c_master_transmit_receive(s_pca, &reg, 1, out, 1, 500);
    ESP_LOGI(TAG, "[PCA-R] reg=0x%02X -> 0x%02X rc=%s",
             reg, (unsigned)(out ? *out : 0xFF), esp_err_to_name(r));
    return r;
}

/* Read a single channel's LED_OFF 12-bit tick count; returns 0 on error. */
static uint16_t pca_read_off_ticks(uint8_t ch)
{
    uint8_t reg_l = (uint8_t)(PCA9685_LED0_ON_L + 4 * ch + 2);  /* OFF_L */
    uint8_t lh[2] = { 0, 0 };
    if (i2c_master_transmit_receive(s_pca, &reg_l, 1, lh, 2, 500) != ESP_OK) return 0;
    return (uint16_t)(((lh[1] & 0x0F) << 8) | lh[0]);
}

/* Dump PCA9685 state to the log. tag is a short caller marker, e.g. "boot",
 * "recover", "post-write". Reads MODE1, MODE2, PRESCALE, then the OFF_L/OFF_H
 * of every channel 0..7. Cheap enough to call on every /diag hit. */
static void pca_dump_state(const char *tag)
{
    uint8_t m1 = 0xFF, m2 = 0xFF, pre = 0xFF;
    esp_err_t e1 = pca_read8(PCA9685_MODE1,    &m1);
    esp_err_t e2 = pca_read8(PCA9685_MODE2,    &m2);
    esp_err_t ep = pca_read8(PCA9685_PRESCALE, &pre);
    ESP_LOGI(TAG, "pca[%s] MODE1=0x%02X(%s) MODE2=0x%02X PRESCALE=0x%02X (reads=%s/%s/%s)",
             tag, m1,
             (m1 & 0x20) ? "AI=1" : "AI=0",
             m2, pre,
             esp_err_to_name(e1), esp_err_to_name(e2), esp_err_to_name(ep));
    for (int ch = 0; ch < SESAME_SERVO_COUNT; ch++) {
        uint16_t t = pca_read_off_ticks((uint8_t)ch);
        ESP_LOGI(TAG, "pca[%s]  ch%d OFF=%u (want ~%u for %d°)",
                 tag, ch, t,
                 (unsigned)deg_to_ticks(s_physical_pos_deg[ch]),
                 s_physical_pos_deg[ch]);
    }
}

/* Issue a PCA9685 software reset via the I²C general-call address (0x00).
 * This is the documented "known-state" recovery from the datasheet §7.1.4.
 * After this returns, the chip is at POR defaults and MUST be re-initialised
 * by the caller. Returns ESP_OK on bus-level success. */
static esp_err_t pca_swrst(void)
{
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (!bus) return ESP_FAIL;
    i2c_master_dev_handle_t gcall;
    i2c_device_config_t gcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = 0x00,
        .scl_speed_hz    = 100000,
    };
    esp_err_t r = i2c_master_bus_add_device(bus, &gcfg, &gcall);
    if (r != ESP_OK) return r;
    uint8_t cmd = 0x06;
    r = i2c_master_transmit(gcall, &cmd, 1, 500);
    i2c_master_bus_rm_device(gcall);
    vTaskDelay(pdMS_TO_TICKS(2));
    return r;
}

/* Walk the I²C bus and report every ACKing address. */
static void i2c_bus_scan(const char *tag)
{
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (!bus) { ESP_LOGE(TAG, "i2c_scan[%s]: no bus handle", tag); return; }
    char line[128];
    int n = snprintf(line, sizeof(line), "i2c_scan[%s]:", tag);
    int found = 0;
    for (uint8_t a = 0x03; a <= 0x77; a++) {
        if (i2c_master_probe(bus, a, 50) == ESP_OK) {
            int w = snprintf(line + n, sizeof(line) - n, " 0x%02X", a);
            if (w > 0 && (size_t)(n + w) < sizeof(line)) n += w;
            found++;
        }
    }
    if (!found) snprintf(line + n, sizeof(line) - n, " (none)");
    ESP_LOGI(TAG, "%s", line);
}

/* ESP-IDF v5.5 new-I²C-master driver silently drops the 4th data byte of
 * a 5-byte AI-autoincrement write to this PCA9685. Proven 2026-12-27 by
 * /probe: writes OFF_L correctly only when sent as its own 2-byte transfer.
 * Workaround: four single-register writes. ON_L/H always 0 for servo use. */
static esp_err_t pca_set_pwm(uint8_t ch, uint16_t on, uint16_t off)
{
    uint8_t base = (uint8_t)(PCA9685_LED0_ON_L + 4 * ch);
    uint8_t w_on_l[2]  = { (uint8_t)(base + 0), (uint8_t)(on  & 0xFF) };
    uint8_t w_on_h[2]  = { (uint8_t)(base + 1), (uint8_t)(on  >> 8)   };
    uint8_t w_off_l[2] = { (uint8_t)(base + 2), (uint8_t)(off & 0xFF) };
    uint8_t w_off_h[2] = { (uint8_t)(base + 3), (uint8_t)(off >> 8)   };
    esp_err_t r;
    if ((r = i2c_master_transmit(s_pca, w_on_l,  2, 1000)) != ESP_OK) goto fail;
    if ((r = i2c_master_transmit(s_pca, w_on_h,  2, 1000)) != ESP_OK) goto fail;
    if ((r = i2c_master_transmit(s_pca, w_off_l, 2, 1000)) != ESP_OK) goto fail;
    if ((r = i2c_master_transmit(s_pca, w_off_h, 2, 1000)) != ESP_OK) goto fail;
    return ESP_OK;
fail:
    ESP_LOGE(TAG, "pca_set_pwm ch=%u off=%u FAIL rc=%s", ch, off, esp_err_to_name(r));
    return r;
}

static esp_err_t pca_program_mode1_and_prescale(void)
{
    ESP_LOGI(TAG, "[PCA-INIT] >>> enter program(sleep->prescale->wake)");
    esp_err_t r;
    if ((r = pca_write8(PCA9685_MODE1, 0x10)) != ESP_OK) goto done;
    uint8_t prescale = (uint8_t)lroundf(25000000.0f / (4096.0f * (float)SERVO_FREQ_HZ)) - 1;
    if ((r = pca_write8(PCA9685_PRESCALE, prescale)) != ESP_OK) goto done;
    if ((r = pca_write8(PCA9685_MODE1, 0x20)) != ESP_OK) goto done;  /* wake + AI */
    vTaskDelay(pdMS_TO_TICKS(5));
    uint8_t m1_check = 0xFF;
    pca_read8(PCA9685_MODE1, &m1_check);
    ESP_LOGI(TAG, "[PCA-INIT] post-wake MODE1=0x%02X (expect 0x20)", m1_check);
done:
    ESP_LOGI(TAG, "[PCA-INIT] <<< exit rc=%s", esp_err_to_name(r));
    return r;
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
    ESP_LOGI(TAG, "[PCA-INIT] device added @0x%02X", PCA9685_ADDR);

    esp_err_t probe_rc = i2c_master_probe(bus, PCA9685_ADDR, 100);
    ESP_LOGI(TAG, "[PCA-INIT] probe rc=%s", esp_err_to_name(probe_rc));
    if (probe_rc != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 not ACKing at 0x%02X", PCA9685_ADDR);
        return ESP_ERR_NOT_FOUND;
    }

    /* Log inherited state BEFORE we scribble on the chip. If this shows
     * AI=1 + nonzero OFF ticks already, then the harness was flashed but
     * the chip was never actually depowered — exactly the stateful case
     * where instant-writes don't fix shaking. */
    i2c_bus_scan("boot-pre");
    pca_dump_state("boot-pre");

    esp_err_t pr = pca_program_mode1_and_prescale();
    pca_dump_state("boot-post");
    pca_dump_state("post-init-return");
    return pr;
}

/* Verify MODE1 still has AI=1. If the chip looks like it's been power-cycled
 * (MODE1 lost the AI bit, usually reads back as 0x01 = POR default), re-run
 * the wake sequence. Must be called with s_pca_mutex held. */
static void pca_recover_if_drifted(void)
{
    uint8_t m1 = 0xFF;
    uint8_t reg = PCA9685_MODE1;
    esp_err_t rr = i2c_master_transmit_receive(s_pca, &reg, 1, &m1, 1, 500);
    if (rr != ESP_OK) {
        ESP_LOGW(TAG, "PCA9685 MODE1 read failed: %s", esp_err_to_name(rr));
        return;
    }
    if ((m1 & 0x20) == 0) {
        ESP_LOGW(TAG, "PCA9685 MODE1=0x%02X (AI=0) — reprogramming", m1);
        esp_err_t r = pca_program_mode1_and_prescale();
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "PCA9685 recovery failed: %s", esp_err_to_name(r));
        }
        pca_dump_state("recover");
    }
}

/* ================= setServoAngle / delayWithFace (sequences.h hooks) ===== */

void setServoAngle(uint8_t logical_ch, int angle)
{
    if (logical_ch >= SESAME_SERVO_COUNT) return;
    if (angle < 0)   angle = 0;
    if (angle > 180) angle = 180;
    /* Hip (shoulder) servos — logical 0..3 (R1 R2 L1 L2) — bind against
     * the body at the extremes and stall; clamp to a safe band. Per-servo
     * overrides tighten the floor/ceiling where the joint hits earlier:
     *   R1 (ch 0): lo 80 (binds low)
     *   L1 (ch 2): hi 100 (binds high)
     */
    if (logical_ch <= 3) {
        int lo = (logical_ch == 0) ? 80 : 60;
        int hi = (logical_ch == 2) ? 100 : 120;
        if (angle < lo) angle = lo;
        if (angle > hi) angle = hi;
    }
    /* Knee servos — logical 4..7 (R4 R3 L3 L4) — keep a small margin
     * off the mechanical endstops so the gears don't strain. */
    else {
        if (angle < 5)   angle = 5;
        if (angle > 175) angle = 175;
    }
    uint8_t phys = s_logical_to_physical[logical_ch];
    if (xSemaphoreTake(s_pca_mutex, portMAX_DELAY) == pdTRUE) {
        pca_recover_if_drifted();
        pca_set_pwm(phys, 0, deg_to_ticks(angle));
        s_physical_pos_deg[phys] = angle;
        xSemaphoreGive(s_pca_mutex);
    }
}

/* Move a logical servo from its current angle to `target` over `ms` ms,
 * interpolating in ~20 ms frames (one PWM period). ms<=0 falls back to an
 * instant write. */
static void setServoAngleSlow(uint8_t logical_ch, int target, int ms)
{
    if (logical_ch >= SESAME_SERVO_COUNT) return;
    if (target < 0)   target = 0;
    if (target > 180) target = 180;
    if (ms <= 0) { setServoAngle(logical_ch, target); return; }

    uint8_t phys = s_logical_to_physical[logical_ch];
    int start = s_physical_pos_deg[phys];
    int steps = ms / 20;
    if (steps < 1) steps = 1;
    for (int i = 1; i <= steps; i++) {
        int a = start + ((target - start) * i) / steps;
        setServoAngle(logical_ch, a);
        vTaskDelay(pdMS_TO_TICKS(20));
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
    /* Default to a slow-ish move so sequences of back-to-back HTTP calls
     * actually show travel instead of juddering. Explicit ms=0 is still
     * honoured and writes instantly. */
    int ms = 400;
    if (query_arg(req, "ms", v, sizeof(v))) ms = atoi(v);
    if (ch < 0 || ch >= SESAME_SERVO_COUNT) return send_text(req, 400, "ch out of range (0..7)\n");
    if (ms < 0)     ms = 0;
    if (ms > 10000) ms = 10000;
    setServoAngleSlow((uint8_t)ch, deg, ms);
    char body[112];
    snprintf(body, sizeof(body), "%s (logical %d, phys %u) <- %d deg over %d ms\n",
             s_logical_name[ch], ch, s_logical_to_physical[ch], deg, ms);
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

/* /diag           — dump PCA9685 state as JSON (and to the serial log).
 * /diag?reset=1   — issue PCA9685 software reset (general-call 0x06),
 *                   then re-run program_mode1_and_prescale, then dump.
 *                   Use this when the chip is in a stuck state and a
 *                   plain MODE1 reprogram isn't bringing it back.
 * /diag?scan=1    — also walk the I²C bus for ACKing addresses. */
/* Surgical probe: write a specified OFF tick to one channel, then read it
 * back immediately, log every step with explicit error names. Also probes
 * the other two devices on the bus (0x18, 0x24) with a single-byte read so
 * we can prove the I²C master is generally functional even if the PCA is
 * misbehaving. Query: /probe?ch=N&off=T  (defaults ch=0 off=1000). */
static esp_err_t h_probe(httpd_req_t *req)
{
    char v[16];
    int ch = 0;
    unsigned off = 1000;
    if (query_arg(req, "ch",  v, sizeof(v))) ch  = atoi(v);
    if (query_arg(req, "off", v, sizeof(v))) off = (unsigned)atoi(v);
    if (ch < 0 || ch > 15) ch = 0;
    if (off > 4095) off = 4095;

    if (xSemaphoreTake(s_pca_mutex, portMAX_DELAY) != pdTRUE) {
        return send_text(req, 500, "mutex\n");
    }

    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();

    /* Pre-read — what's there now? */
    uint16_t pre = pca_read_off_ticks((uint8_t)ch);
    ESP_LOGW(TAG, "/probe ch=%d PRE OFF=%u", ch, pre);

    /* Surgical write with full error reporting. */
    uint8_t buf[5] = {
        (uint8_t)(PCA9685_LED0_ON_L + 4 * ch),
        0x00, 0x00,
        (uint8_t)(off & 0xFF),
        (uint8_t)(off >> 8),
    };
    esp_err_t wr = i2c_master_transmit(s_pca, buf, sizeof(buf), 1000);
    ESP_LOGW(TAG, "/probe ch=%d WRITE 5-byte off=%u rc=%s", ch, off, esp_err_to_name(wr));

    /* BURST-SPLIT PROBE: if the 5-byte autoincrement write silently drops
     * one data byte (byte 4 = OFF_L), splitting into per-register writes
     * should land cleanly. This tells us whether the bug is AI-write
     * framing or something else. */
    uint8_t off_l_only[2] = { (uint8_t)(PCA9685_LED0_ON_L + 4 * ch + 2), (uint8_t)(off & 0xFF) };
    uint8_t off_h_only[2] = { (uint8_t)(PCA9685_LED0_ON_L + 4 * ch + 3), (uint8_t)(off >> 8) };
    esp_err_t wl = i2c_master_transmit(s_pca, off_l_only, 2, 1000);
    esp_err_t wh = i2c_master_transmit(s_pca, off_h_only, 2, 1000);
    ESP_LOGW(TAG, "/probe ch=%d WRITE split OFF_L=%02X rc=%s OFF_H=%02X rc=%s",
             ch, off & 0xFF, esp_err_to_name(wl), off >> 8, esp_err_to_name(wh));

    /* Immediate read-back. */
    uint16_t post = pca_read_off_ticks((uint8_t)ch);
    ESP_LOGW(TAG, "/probe ch=%d POST OFF=%u (wanted=%u, match=%s)",
             ch, post, off,
             post == off ? "YES" : "NO");

    /* Also probe MODE1 single-byte write to force a state change we can
     * observe. Write 0x30 (AI=1, RESTART=1), read back. */
    uint8_t m1_before = 0xFF, m1_after = 0xFF;
    pca_read8(PCA9685_MODE1, &m1_before);
    esp_err_t mw = pca_write8(PCA9685_MODE1, 0x30);
    pca_read8(PCA9685_MODE1, &m1_after);
    ESP_LOGW(TAG, "/probe MODE1 before=0x%02X write=0x30 rc=%s after=0x%02X",
             m1_before, esp_err_to_name(mw), m1_after);
    /* Restore AI=1 wake state. */
    pca_write8(PCA9685_MODE1, 0x20);

    /* Probe other known devices on the bus with a 1-byte read — proves the
     * I²C master isn't completely wedged. Results logged. */
    bool ok18 = false, ok24 = false;
    if (bus) {
        i2c_master_dev_handle_t dev;
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .scl_speed_hz    = 100000,
        };
        cfg.device_address = 0x18;
        if (i2c_master_bus_add_device(bus, &cfg, &dev) == ESP_OK) {
            uint8_t reg = 0x0F, who = 0;
            esp_err_t r = i2c_master_transmit_receive(dev, &reg, 1, &who, 1, 300);
            ESP_LOGW(TAG, "/probe 0x18 whoami(reg0x0F)=0x%02X rc=%s", who, esp_err_to_name(r));
            ok18 = (r == ESP_OK);
            i2c_master_bus_rm_device(dev);
        }
        cfg.device_address = 0x24;
        if (i2c_master_bus_add_device(bus, &cfg, &dev) == ESP_OK) {
            uint8_t reg = 0x00, who = 0;
            esp_err_t r = i2c_master_transmit_receive(dev, &reg, 1, &who, 1, 300);
            ESP_LOGW(TAG, "/probe 0x24 reg0=0x%02X rc=%s", who, esp_err_to_name(r));
            ok24 = (r == ESP_OK);
            i2c_master_bus_rm_device(dev);
        }
    }

    xSemaphoreGive(s_pca_mutex);

    char body[384];
    snprintf(body, sizeof(body),
        "{\"ch\":%d,\"off_wanted\":%u,\"off_pre\":%u,\"off_post\":%u,"
        "\"write_rc\":\"%s\",\"match\":%s,"
        "\"mode1_before\":\"0x%02X\",\"mode1_after_write_0x30\":\"0x%02X\",\"mode1_write_rc\":\"%s\","
        "\"dev_0x18_ok\":%s,\"dev_0x24_ok\":%s}\n",
        ch, off, pre, post,
        esp_err_to_name(wr),
        post == off ? "true" : "false",
        m1_before, m1_after, esp_err_to_name(mw),
        ok18 ? "true" : "false",
        ok24 ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    return send_text(req, 200, body);
}

static esp_err_t h_diag(httpd_req_t *req)
{
    char v[8];
    bool do_reset = query_arg(req, "reset", v, sizeof(v));
    bool do_scan  = query_arg(req, "scan",  v, sizeof(v));

    if (xSemaphoreTake(s_pca_mutex, portMAX_DELAY) != pdTRUE) {
        return send_text(req, 500, "mutex\n");
    }

    if (do_scan) i2c_bus_scan("diag");

    esp_err_t reset_rc = ESP_OK;
    if (do_reset) {
        reset_rc = pca_swrst();
        ESP_LOGW(TAG, "/diag?reset=1 SWRST rc=%s", esp_err_to_name(reset_rc));
        esp_err_t pr = pca_program_mode1_and_prescale();
        ESP_LOGW(TAG, "/diag?reset=1 reprogram rc=%s", esp_err_to_name(pr));
        /* Re-push every channel's last target so we don't leave the chip
         * with zero-width pulses (which look like "failed to move" at
         * the servo end). */
        for (int ch = 0; ch < SESAME_SERVO_COUNT; ch++) {
            uint8_t phys = s_logical_to_physical[ch];
            pca_set_pwm(phys, 0, deg_to_ticks(s_physical_pos_deg[phys]));
        }
    }

    pca_dump_state(do_reset ? "post-reset" : "diag");

    /* Build a compact JSON response. */
    uint8_t m1 = 0xFF, m2 = 0xFF, pre = 0xFF;
    pca_read8(PCA9685_MODE1,    &m1);
    pca_read8(PCA9685_MODE2,    &m2);
    pca_read8(PCA9685_PRESCALE, &pre);
    uint16_t off[SESAME_SERVO_COUNT];
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) off[i] = pca_read_off_ticks((uint8_t)i);

    xSemaphoreGive(s_pca_mutex);

    char body[512];
    int n = snprintf(body, sizeof(body),
        "{\"mode1\":\"0x%02X\",\"mode1_ai\":%d,\"mode2\":\"0x%02X\",\"prescale\":\"0x%02X\","
        "\"reset_issued\":%s,\"reset_rc\":\"%s\",\"off_ticks\":[",
        m1, (m1 & 0x20) ? 1 : 0, m2, pre,
        do_reset ? "true" : "false",
        esp_err_to_name(reset_rc));
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) {
        n += snprintf(body + n, sizeof(body) - n, "%s%u", i ? "," : "", off[i]);
    }
    snprintf(body + n, sizeof(body) - n, "]}\n");

    httpd_resp_set_type(req, "application/json");
    return send_text(req, 200, body);
}

/* /raw — full PCA9685 state: MODE1, MODE2, PRESCALE + every LED register. */
static esp_err_t h_raw(httpd_req_t *req)
{
    if (xSemaphoreTake(s_pca_mutex, portMAX_DELAY) != pdTRUE) {
        return send_text(req, 500, "mutex\n");
    }

    uint8_t m1 = 0xFF, m2 = 0xFF, pre = 0xFF;
    pca_read8(PCA9685_MODE1,    &m1);
    pca_read8(PCA9685_MODE2,    &m2);
    pca_read8(PCA9685_PRESCALE, &pre);
    uint8_t led[64];
    for (int i = 0; i < 64; i++) {
        uint8_t reg = (uint8_t)(PCA9685_LED0_ON_L + i);
        if (pca_read8(reg, &led[i]) != ESP_OK) led[i] = 0xFF;
    }

    xSemaphoreGive(s_pca_mutex);

    char body[640];
    int n = snprintf(body, sizeof(body),
        "{\"mode1\":\"0x%02X\",\"mode2\":\"0x%02X\",\"prescale\":\"0x%02X\","
        "\"uptime_ms\":%llu,\"led_regs\":[",
        m1, m2, pre,
        (unsigned long long)(esp_timer_get_time() / 1000));
    for (int i = 0; i < 64; i++) {
        n += snprintf(body + n, sizeof(body) - n, "%s%u", i ? "," : "", led[i]);
    }
    snprintf(body + n, sizeof(body) - n, "]}\n");

    httpd_resp_set_type(req, "application/json");
    return send_text(req, 200, body);
}

static httpd_handle_t start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 16;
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
        { .uri = "/diag",       .method = HTTP_GET, .handler = h_diag },
        { .uri = "/raw",        .method = HTTP_GET, .handler = h_raw },
        { .uri = "/probe",      .method = HTTP_GET, .handler = h_probe },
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

    /* Address-hunt: PCA9685 was moved off 0x40 to dodge the ES7210 collision.
     * Scan the bus BEFORE pca_init so we see where the chip landed even if
     * pca_init's probe fails at the compiled address. */
    i2c_bus_scan("addr-hunt");

    xTaskCreate(user_led_task, "user_led", 2048, NULL, 2, NULL);

    s_pca_mutex = xSemaphoreCreateMutex();
    s_motion_wake = xSemaphoreCreateBinary();
    esp_err_t pca_rc = pca_init();
    if (pca_rc != ESP_OK) {
        ESP_LOGE(TAG, "pca_init failed: %s — staying up so HTTP + scan still work",
                 esp_err_to_name(pca_rc));
    }
    pca_dump_state("after-pca-init");
    for (int ch = 0; ch < NUM_PCA_CHANNELS; ch++) s_physical_pos_deg[ch] = 90;

    xTaskCreate(motion_task, "motion", 6144, NULL, 5, NULL);
    vTaskDelay(pdMS_TO_TICKS(50));
    pca_dump_state("after-motion-task");

    /* Boot-up pose: send every servo to 90° (hip-neutral) so the robot
     * doesn't strain against its mechanical limits when the servo rail
     * is reconnected — STAND is what we're actively debugging. */
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) setServoAngle(i, 90);
    pca_dump_state("after-boot-pose");

    ESP_ERROR_CHECK(example_connect());
    pca_dump_state("after-wifi-connect");

    httpd_handle_t http = start_http();
    if (!http) ESP_LOGE(TAG, "HTTP server did not start");
    else       ESP_LOGI(TAG, "HTTP server listening on :80");
    pca_dump_state("after-http-start");

    ESP_LOGI(TAG, "ready. try:  curl http://<ip>/pose?name=stand");
    pca_dump_state("http-ready");
}
