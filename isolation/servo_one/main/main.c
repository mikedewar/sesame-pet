/* Minimal single-servo PCA9685 bring-up on channel 0.
 *
 * Wiring assumed for this test:
 *   - One hobby servo plugged into PCA9685 output channel 0.
 *   - Buck + LiPo on the PCA9685 V+ / GND screw terminals.
 *   - I2C (SDA/SCL) from the ESP32-S3-CAM-OV5640 BSP bus to the PCA9685
 *     SDA/SCL pins (same shared bus as camera/IO-expander; address 0x40).
 *   - ESP32 on USB (for flashing + logs).
 *
 * The firmware does ONE thing: expose channel 0 of the PCA9685 over HTTP
 * so we can command angles directly, with zero pose/gait machinery in the
 * way. If a servo plugged into channel 0 doesn't move with this firmware
 * then the problem is below the firmware (wiring/power/chip).
 *
 * Endpoints on port 80:
 *   GET /             one-line status + current deg + current ticks
 *   GET /servo?deg=N  write channel 0 to N degrees (0..180)
 *   GET /ticks?v=N    write channel 0 with raw PCA9685 ticks (0..4095)
 *                     (bypasses deg_to_ticks so we can verify with widths
 *                      that match a 1 ms / 1.5 ms / 2 ms pulse spec)
 *   GET /center       write channel 0 to 90 deg
 *   GET /sweep        90 -> 0 -> 180 -> 90 with 500 ms between stops
 *   GET /regs         read back MODE1/MODE2/PRESCALE + LED0_* registers
 *                     straight out of the chip so we can see what it's
 *                     really doing
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
#include "driver/i2c_master.h"

#include "protocol_examples_common.h"
#include "bsp/esp-bsp.h"

static const char *TAG = "servo_one";

/* ---------------- PCA9685 --------------------------------------------- */

#define PCA9685_ADDR       0x40
#define REG_MODE1          0x00
#define REG_MODE2          0x01
#define REG_LED0_ON_L      0x06
#define REG_PRESCALE       0xFE

#define SERVO_FREQ_HZ      50
#define PERIOD_US          20000
#define PWM_RESOLUTION     4096

/* Same pulse-width range as servo_wifi so this test matches the
 * known-good path exactly. Widen later if we need to. */
#define PULSE_MIN_US       732
#define PULSE_MAX_US       2929

#define CHANNEL            0  /* the ONE channel we talk to */

static i2c_master_dev_handle_t s_pca;
static int s_last_deg = 90;
static int s_last_ticks = 0;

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

/* Single-register writes, NO auto-increment. In case auto-inc is somehow
 * off despite MODE1 saying 0x20, this version will still land. */
static esp_err_t pca_set_pwm_slow(uint8_t ch, uint16_t on, uint16_t off)
{
    uint8_t base = REG_LED0_ON_L + 4 * ch;
    esp_err_t r;
    if ((r = pca_write8(base + 0, (uint8_t)(on & 0xFF)))  != ESP_OK) return r;
    if ((r = pca_write8(base + 1, (uint8_t)(on >> 8)))    != ESP_OK) return r;
    if ((r = pca_write8(base + 2, (uint8_t)(off & 0xFF))) != ESP_OK) return r;
    if ((r = pca_write8(base + 3, (uint8_t)(off >> 8)))   != ESP_OK) return r;
    return ESP_OK;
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

    ESP_ERROR_CHECK(pca_write8(REG_MODE1, 0x10));           /* sleep */
    uint8_t prescale = (uint8_t)lroundf(25000000.0f / (4096.0f * (float)SERVO_FREQ_HZ)) - 1;
    ESP_ERROR_CHECK(pca_write8(REG_PRESCALE, prescale));
    ESP_ERROR_CHECK(pca_write8(REG_MODE1, 0x20));           /* wake + auto-inc */
    vTaskDelay(pdMS_TO_TICKS(5));

    uint8_t m1 = 0, m2 = 0, pre = 0;
    pca_read8(REG_MODE1,    &m1);
    pca_read8(REG_MODE2,    &m2);
    pca_read8(REG_PRESCALE, &pre);
    ESP_LOGI(TAG, "PCA9685 up: MODE1=0x%02X MODE2=0x%02X PRESCALE=0x%02X (expect ~0x79)", m1, m2, pre);

    /* Centre channel 0 explicitly. */
    s_last_ticks = deg_to_ticks(90);
    ESP_ERROR_CHECK(pca_set_pwm_raw(CHANNEL, 0, s_last_ticks));
    ESP_LOGI(TAG, "ch %d centered: deg=90 ticks=%d", CHANNEL, s_last_ticks);
    return ESP_OK;
}

/* ---------------- HTTP ------------------------------------------------ */

static bool query_arg(httpd_req_t *req, const char *key, char *out, size_t out_sz)
{
    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen == 0 || qlen >= 256) return false;
    char q[256];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
    return httpd_query_key_value(q, key, out, out_sz) == ESP_OK;
}

static esp_err_t send_text(httpd_req_t *req, int code, const char *body)
{
    char status[8]; snprintf(status, sizeof(status), "%d", code);
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t h_root(httpd_req_t *req)
{
    char body[128];
    snprintf(body, sizeof(body),
             "servo_one ch=%d last_deg=%d last_ticks=%d uptime_ms=%" PRId64 "\n",
             CHANNEL, s_last_deg, s_last_ticks, esp_timer_get_time() / 1000);
    return send_text(req, 200, body);
}

static esp_err_t h_servo(httpd_req_t *req)
{
    char v[16];
    if (!query_arg(req, "deg", v, sizeof(v))) return send_text(req, 400, "need deg\n");
    int deg = atoi(v);
    if (deg < 0 || deg > 180) return send_text(req, 400, "deg 0..180\n");
    uint16_t ticks = deg_to_ticks(deg);
    esp_err_t r = pca_set_pwm_raw(CHANNEL, 0, ticks);
    if (r != ESP_OK) {
        char err[64]; snprintf(err, sizeof(err), "i2c err: %s\n", esp_err_to_name(r));
        return send_text(req, 502, err);
    }
    s_last_deg = deg; s_last_ticks = ticks;
    char body[64]; snprintf(body, sizeof(body), "ch %d <- %d deg (ticks=%d)\n", CHANNEL, deg, ticks);
    return send_text(req, 200, body);
}

static esp_err_t h_ticks(httpd_req_t *req)
{
    char v[16];
    if (!query_arg(req, "v", v, sizeof(v))) return send_text(req, 400, "need v\n");
    int ticks = atoi(v);
    if (ticks < 0 || ticks > 4095) return send_text(req, 400, "v 0..4095\n");
    esp_err_t r = pca_set_pwm_raw(CHANNEL, 0, (uint16_t)ticks);
    if (r != ESP_OK) {
        char err[64]; snprintf(err, sizeof(err), "i2c err: %s\n", esp_err_to_name(r));
        return send_text(req, 502, err);
    }
    s_last_deg = -1; s_last_ticks = ticks;
    char body[64]; snprintf(body, sizeof(body), "ch %d <- raw ticks=%d\n", CHANNEL, ticks);
    return send_text(req, 200, body);
}

static esp_err_t h_center(httpd_req_t *req)
{
    uint16_t ticks = deg_to_ticks(90);
    pca_set_pwm_raw(CHANNEL, 0, ticks);
    s_last_deg = 90; s_last_ticks = ticks;
    return send_text(req, 200, "centered\n");
}

static esp_err_t h_sweep(httpd_req_t *req)
{
    int points[] = { 90, 0, 90, 180, 90 };
    for (size_t i = 0; i < sizeof(points)/sizeof(points[0]); i++) {
        uint16_t t = deg_to_ticks(points[i]);
        pca_set_pwm_raw(CHANNEL, 0, t);
        s_last_deg = points[i]; s_last_ticks = t;
        ESP_LOGI(TAG, "sweep: %d deg ticks=%d", points[i], t);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    return send_text(req, 200, "swept\n");
}

static esp_err_t h_regs(httpd_req_t *req)
{
    uint8_t m1=0, m2=0, pre=0;
    pca_read8(REG_MODE1,    &m1);
    pca_read8(REG_MODE2,    &m2);
    pca_read8(REG_PRESCALE, &pre);
    char body[1024];
    int n = snprintf(body, sizeof(body),
        "MODE1=0x%02X MODE2=0x%02X PRESCALE=0x%02X\n", m1, m2, pre);
    for (int ch = 0; ch < 16; ch++) {
        uint8_t on_l=0, on_h=0, off_l=0, off_h=0;
        pca_read8(REG_LED0_ON_L + 4*ch + 0, &on_l);
        pca_read8(REG_LED0_ON_L + 4*ch + 1, &on_h);
        pca_read8(REG_LED0_ON_L + 4*ch + 2, &off_l);
        pca_read8(REG_LED0_ON_L + 4*ch + 3, &off_h);
        uint16_t on  = ((uint16_t)on_h  << 8) | on_l;
        uint16_t off = ((uint16_t)off_h << 8) | off_l;
        n += snprintf(body+n, sizeof(body)-n,
            "ch%-2d ON=%4u OFF=%4u\n", ch, on, off);
        if (n >= (int)sizeof(body)-32) break;
    }
    return send_text(req, 200, body);
}

static esp_err_t h_slow(httpd_req_t *req)
{
    char v[16];
    if (!query_arg(req, "v", v, sizeof(v))) return send_text(req, 400, "need v\n");
    int ticks = atoi(v);
    if (ticks < 0 || ticks > 4095) return send_text(req, 400, "v 0..4095\n");
    esp_err_t r = pca_set_pwm_slow(CHANNEL, 0, (uint16_t)ticks);
    if (r != ESP_OK) return send_text(req, 502, esp_err_to_name(r));
    s_last_deg = -1; s_last_ticks = ticks;
    char body[80]; snprintf(body, sizeof(body), "ch %d <- slow ticks=%d\n", CHANNEL, ticks);
    return send_text(req, 200, body);
}

/* Force loud 50% duty cycle — should make ANY servo plugged into ch0
 * either buzz loudly or try to slam to an end-stop. If nothing happens
 * from this, no PWM is reaching pin 0 at all. */
static esp_err_t h_buzz(httpd_req_t *req)
{
    /* Prove the bus is alive: probe, read MODE1/PRESCALE, write, read-back. */
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    esp_err_t probe = i2c_master_probe(bus, PCA9685_ADDR, 100);
    ESP_LOGW(TAG, "buzz: probe(0x%02X)=%s", PCA9685_ADDR, esp_err_to_name(probe));

    uint8_t m1 = 0xAA, pre = 0xAA;
    esp_err_t rm = pca_read8(REG_MODE1, &m1);
    esp_err_t rp = pca_read8(REG_PRESCALE, &pre);
    ESP_LOGW(TAG, "buzz: pre-write MODE1=0x%02X (r=%s) PRESCALE=0x%02X (r=%s)",
             m1, esp_err_to_name(rm), pre, esp_err_to_name(rp));

    esp_err_t rw = pca_write8(REG_MODE1, 0x20);   /* wake + auto-inc */
    ESP_LOGW(TAG, "buzz: write MODE1=0x20 -> %s", esp_err_to_name(rw));
    vTaskDelay(pdMS_TO_TICKS(5));

    esp_err_t r = pca_set_pwm_raw(CHANNEL, 0, 2048);
    ESP_LOGW(TAG, "buzz: write ch0 ON=0 OFF=2048 -> %s", esp_err_to_name(r));

    /* Read back the LED0 registers one-by-one (no auto-inc) to see what
     * actually landed. */
    uint8_t b[4] = {0};
    pca_read8(REG_LED0_ON_L + 0, &b[0]);
    pca_read8(REG_LED0_ON_L + 1, &b[1]);
    pca_read8(REG_LED0_ON_L + 2, &b[2]);
    pca_read8(REG_LED0_ON_L + 3, &b[3]);
    ESP_LOGW(TAG, "buzz: LED0 regs after write = %02X %02X %02X %02X (ON=%u OFF=%u)",
             b[0], b[1], b[2], b[3],
             (unsigned)((b[1]<<8)|b[0]), (unsigned)((b[3]<<8)|b[2]));

    if (r != ESP_OK) return send_text(req, 502, esp_err_to_name(r));
    s_last_ticks = 2048;

    char body[256];
    snprintf(body, sizeof(body),
        "probe=%s MODE1=0x%02X PRESCALE=0x%02X write=%s "
        "LED0=%02X %02X %02X %02X\n",
        esp_err_to_name(probe), m1, pre, esp_err_to_name(r),
        b[0], b[1], b[2], b[3]);
    return send_text(req, 200, body);
}

/* Try turning OFF the chip entirely with the FULL_OFF bit on all channels.
 * This writes OFF_H=0x10 on ch0, which should silence the pin. If the
 * servo stops buzzing when we hit /off and starts again when we hit /buzz,
 * that proves the chip IS responding to writes. */
/* Does a write to *any* register actually land?
 *
 * Writing PRESCALE requires MODE1.SLEEP=1 first (datasheet). So:
 *   1. read PRESCALE now
 *   2. sleep the chip
 *   3. write a bogus PRESCALE (0xAB)
 *   4. read it back
 *   5. restore normal PRESCALE (0x79 for 50 Hz) and wake
 *   6. report both reads
 *
 * If step 4 reads back 0xAB, writes DO land — LED-register trouble is
 * something else. If it reads back 0x79 (or anything but 0xAB), writes
 * are being ghost-ACK'd and the device at 0x40 isn't doing what we
 * think.
 */
/* Does an LED0 register accept + hold a single-byte write?
 * Writes 0xAA to LED0_ON_L alone (no autoinc, no burst), reads it back,
 * then zeros it. */
static esp_err_t h_ledtest(httpd_req_t *req)
{
    uint8_t before = 0, after = 0, after_zero = 0;
    pca_read8(REG_LED0_ON_L, &before);
    pca_write8(REG_LED0_ON_L, 0xAA);
    pca_read8(REG_LED0_ON_L, &after);
    pca_write8(REG_LED0_ON_L, 0x00);
    pca_read8(REG_LED0_ON_L, &after_zero);
    char body[128];
    snprintf(body, sizeof(body),
        "LED0_ON_L: before=0x%02X after-0xAA=0x%02X after-0x00=0x%02X\n",
        before, after, after_zero);
    return send_text(req, 200, body);
}

static esp_err_t h_writetest(httpd_req_t *req)
{
    uint8_t before = 0, after = 0, final = 0;
    pca_read8(REG_PRESCALE, &before);

    pca_write8(REG_MODE1, 0x10);          /* sleep */
    vTaskDelay(pdMS_TO_TICKS(5));
    pca_write8(REG_PRESCALE, 0xAB);       /* bogus */
    pca_read8(REG_PRESCALE, &after);
    pca_write8(REG_PRESCALE, 0x79);       /* restore */
    pca_write8(REG_MODE1, 0x20);          /* wake + auto-inc */
    vTaskDelay(pdMS_TO_TICKS(5));
    pca_read8(REG_PRESCALE, &final);

    ESP_LOGW(TAG, "writetest: PRESCALE before=0x%02X after-write-0xAB=0x%02X final=0x%02X",
             before, after, final);

    char body[128];
    snprintf(body, sizeof(body),
        "PRESCALE: before=0x%02X after_bogus_write=0x%02X final=0x%02X\n"
        "(expect after=0xAB final=0x79 if writes work)\n",
        before, after, final);
    return send_text(req, 200, body);
}

static esp_err_t h_scan(httpd_req_t *req)
{
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    char body[1024];
    int n = snprintf(body, sizeof(body), "i2c scan (SDA=8 SCL=7 @400kHz):\n");
    for (uint8_t a = 0x03; a <= 0x77; a++) {
        if (i2c_master_probe(bus, a, 50) == ESP_OK) {
            n += snprintf(body+n, sizeof(body)-n, "  0x%02X ACK\n", a);
            if (n >= (int)sizeof(body)-16) break;
        }
    }
    return send_text(req, 200, body);
}

static esp_err_t h_off(httpd_req_t *req)
{
    esp_err_t r = pca_set_pwm_raw(CHANNEL, 0, 0x1000);
    if (r != ESP_OK) return send_text(req, 502, esp_err_to_name(r));
    return send_text(req, 200, "ch0 FULL_OFF\n");
}

static httpd_handle_t start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 16;
    httpd_handle_t s = NULL;
    ESP_ERROR_CHECK(httpd_start(&s, &cfg));
    static const httpd_uri_t uris[] = {
        { .uri = "/",        .method = HTTP_GET, .handler = h_root   },
        { .uri = "/servo",   .method = HTTP_GET, .handler = h_servo  },
        { .uri = "/ticks",   .method = HTTP_GET, .handler = h_ticks  },
        { .uri = "/center",  .method = HTTP_GET, .handler = h_center },
        { .uri = "/sweep",   .method = HTTP_GET, .handler = h_sweep  },
        { .uri = "/regs",    .method = HTTP_GET, .handler = h_regs   },
        { .uri = "/slow",    .method = HTTP_GET, .handler = h_slow   },
        { .uri = "/buzz",    .method = HTTP_GET, .handler = h_buzz   },
        { .uri = "/off",     .method = HTTP_GET, .handler = h_off    },
        { .uri = "/scan",    .method = HTTP_GET, .handler = h_scan   },
        { .uri = "/writetest", .method = HTTP_GET, .handler = h_writetest },
        { .uri = "/ledtest",   .method = HTTP_GET, .handler = h_ledtest   },
    };
    for (size_t i = 0; i < sizeof(uris)/sizeof(uris[0]); i++) {
        httpd_register_uri_handler(s, &uris[i]);
    }
    ESP_LOGI(TAG, "http server up: /, /servo?deg=, /ticks?v=, /center, /sweep, /regs");
    return s;
}

/* ---------------- app_main -------------------------------------------- */

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* BSP brings up the shared I2C bus the PCA9685 sits on. */
    ESP_ERROR_CHECK(bsp_i2c_init());

    ESP_ERROR_CHECK(pca_init());

    ESP_ERROR_CHECK(example_connect());
    start_http();
    ESP_LOGI(TAG, "ready: curl http://<ip>/sweep");
}
