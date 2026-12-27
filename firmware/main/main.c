/*
 * sesame-pet full-firmware
 *
 * One ESP32-S3-CAM-OV5640 image for the whole robot:
 *   - Camera (OV5640, 800x600 JPEG, MJPEG on :81, /capture + /snap on :80)
 *   - Stereo mic (ES7210, 16kHz 32-bit, always-on ring; /mic, /wav?secs=N&ch=L|R|M)
 *   - Speaker  (ES8311+NS4150B, /beep?freq=&ms=&vol=; serialises with mic)
 *   - Sonar    (US-100 on UART1 via Waveshare UART header GPIO43/44; /sonar, /sonar/history)
 *   - Servos   (PCA9685 on shared I2C; /servo?ch=N&deg=A, POST /servos JSON bulk, /center)
 *   - Battery  (CH32V003 ADC reg 0x06; calibrated mv = 26.15*raw - 6961; /battery)
 *   - Status   (/status JSON, /logs text, / index)
 *
 * All low-level. Motion primitives (poses, gaits) live Pi-side in the
 * sesame-pilot driver so they can be iterated without reflashing.
 *
 * Sidestepped pitfalls:
 *   - No AFE / no wake-word → no always-on duplex codec open, so the
 *     "mic goes deaf when speaker opens" regression can't trigger. Speaker
 *     is opened on /beep, gated by a mutex that blocks the mic reader
 *     for the beep's duration.
 *   - Camera SCCB pins = -1 with sccb_i2c_port=BSP_I2C_NUM so we reuse
 *     the BSP I2C bus (shared with PCA9685 and CH32V003). Avoids the
 *     zombified-handle trap when two drivers both open I2C masters.
 *   - US-100 on UART1 remuxed to IO43/44 via the Waveshare UART header,
 *     with console on USB-serial-JTAG so we aren't fighting UART0.
 *   - Beep sine buffer is a static BSS, never malloc'd in the audio loop.
 */

#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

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
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "esp_app_desc.h"
#include "nvs_flash.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_io_expander.h"

#include "protocol_examples_common.h"

static const char *TAG = "sesame";

/* ============================================================ */
/*  In-memory log ring (tapped by esp_log_set_vprintf)          */
/* ============================================================ */

#define LOG_LINE_MAX 160
#define LOG_LINES    128    /* ~20 KB of scrollback */

static char     s_log_ring[LOG_LINES][LOG_LINE_MAX];
static uint32_t s_log_write = 0;
static uint32_t s_log_count = 0;
static SemaphoreHandle_t s_log_lock = NULL;

static int log_vprintf_tap(const char *fmt, va_list ap)
{
    char buf[LOG_LINE_MAX];
    va_list ap2;
    va_copy(ap2, ap);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap2);
    va_end(ap2);
    if (n < 0) n = 0;
    if ((size_t)n >= sizeof(buf)) n = sizeof(buf) - 1;
    buf[n] = 0;

    if (s_log_lock && xSemaphoreTake(s_log_lock, 0) == pdTRUE) {
        memcpy(s_log_ring[s_log_write], buf, n + 1);
        s_log_write = (s_log_write + 1) % LOG_LINES;
        if (s_log_count < LOG_LINES) s_log_count++;
        xSemaphoreGive(s_log_lock);
    }
    return vprintf(fmt, ap);
}

/* ============================================================ */
/*  Camera                                                      */
/* ============================================================ */

#define CAM_PIN_XCLK    38
#define CAM_PIN_D7      21
#define CAM_PIN_D6      39
#define CAM_PIN_D5      40
#define CAM_PIN_D4      42
#define CAM_PIN_D3      46
#define CAM_PIN_D2      48
#define CAM_PIN_D1      47
#define CAM_PIN_D0      45
#define CAM_PIN_VSYNC   17
#define CAM_PIN_HREF    18
#define CAM_PIN_PCLK    41

#define PART_BOUNDARY "sesameframe"
static const char *STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t init_camera(void)
{
    camera_config_t cfg = {
        .pin_pwdn = -1, .pin_reset = -1,
        .pin_xclk = CAM_PIN_XCLK,
        /* Shared-bus trap workaround: -1 + sccb_i2c_port makes esp32-camera
         * reuse the BSP I2C bus the rest of the firmware is already on. */
        .pin_sccb_sda = -1, .pin_sccb_scl = -1,
        .sccb_i2c_port = BSP_I2C_NUM,
        .pin_d7 = CAM_PIN_D7, .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5, .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3, .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1, .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC, .pin_href = CAM_PIN_HREF, .pin_pclk = CAM_PIN_PCLK,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_SVGA,
        .jpeg_quality = 12,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST,
    };
    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init: 0x%x", err);
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "camera PID=0x%x", s->id.PID);
        if (s->set_vflip)   s->set_vflip(s, 1);
        if (s->set_hmirror) s->set_hmirror(s, 1);
    }
    return ESP_OK;
}

/* ============================================================ */
/*  PCA9685 + servo map                                         */
/* ============================================================ */

/* Moved off 0x40 (ES7210 codec address collision on this BSP) by bridging A5
 * on the Waveshare PCA9685 breakout — see memory pca9685-off-0x40. */
#define PCA9685_ADDR        0x60
#define PCA9685_MODE1       0x00
#define PCA9685_MODE2       0x01
#define PCA9685_PRESCALE    0xFE
#define PCA9685_LED0_ON_L   0x06
#define PCA9685_LED0_OFF_H  0x09

/* MODE1 bits. Do NOT change the wake value: AI=1 is mandatory for the
 * multi-byte LED-register bursts this driver uses. Writing wake=0x00
 * leaves AI off and every servo write silently collapses into four
 * overwrites of LED*_ON_L — the chip ACKs but nothing moves. Learned
 * the hard way 2026-12-26; see docs/wiring.md § "PCA9685 init". */
#define PCA9685_MODE1_SLEEP 0x10
#define PCA9685_MODE1_WAKE  0x20  /* clear SLEEP + set AI (auto-increment) */

#define SERVO_FREQ_HZ       50
#define PERIOD_US           20000
#define PWM_RESOLUTION      4096

#define PULSE_MIN_US        732
#define PULSE_MAX_US        2929

#define NUM_PCA_CHANNELS    16

/* sequences.h defines SESAME_SERVO_COUNT (and MOTION_* enums) — pulled in
 * early so the arrays below sized by it don't double-define it. */
#include "sequences.h"

/* Logical ServoName → physical PCA9685 channel on this robot,
 * from docs/wiring.md. Logical 0..7 = R1 R2 L1 L2 R4 R3 L3 L4. */
static const uint8_t s_logical_to_physical[SESAME_SERVO_COUNT] = {
     0,  1,  2,  3,  4,  5,  6,  7,
};
static const char *const s_logical_name[SESAME_SERVO_COUNT] = {
    "R1", "R2", "L1", "L2", "R4", "R3", "L3", "L4",
};

static i2c_master_dev_handle_t s_pca = NULL;
static int   s_logical_pos_deg[SESAME_SERVO_COUNT];
static SemaphoreHandle_t s_pca_mutex = NULL;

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

/* Dump PCA9685 state to the log. tag is a short caller marker, e.g. "boot-pre",
 * "boot-post", "recover". Cheap enough to call on every /diag hit. */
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
                 (unsigned)deg_to_ticks(s_logical_pos_deg[ch]),
                 s_logical_pos_deg[ch]);
    }
}

/* Issue a PCA9685 software reset via the I²C general-call address (0x00).
 * Datasheet §7.1.4 known-state recovery. After this the chip is at POR
 * defaults and MUST be re-initialised by the caller. */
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
 * /probe in isolation/servo_wifi: writes OFF_L correctly only when sent as
 * its own 2-byte transfer. Workaround: four single-register writes. */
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

/* Program SLEEP → PRESCALE → WAKE(AI=1). Idempotent; safe to call again
 * at runtime to recover from a lost MODE1 state (e.g. the chip lost power
 * via servo-rail brownout and came back at the POR default of 0x01). */
static esp_err_t pca_program_mode1_and_prescale(void)
{
    ESP_LOGI(TAG, "[PCA-INIT] >>> enter program(sleep->prescale->wake)");
    esp_err_t r;
    if ((r = pca_write8(PCA9685_MODE1, PCA9685_MODE1_SLEEP)) != ESP_OK) goto done;
    uint8_t prescale = (uint8_t)lroundf(25000000.0f / (4096.0f * (float)SERVO_FREQ_HZ)) - 1;
    if ((r = pca_write8(PCA9685_PRESCALE, prescale)) != ESP_OK) goto done;
    if ((r = pca_write8(PCA9685_MODE1, PCA9685_MODE1_WAKE)) != ESP_OK) goto done;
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
    if (!bus) { ESP_LOGE(TAG, "no I2C bus"); return ESP_FAIL; }

    i2c_device_config_t devcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = PCA9685_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &devcfg, &s_pca));
    ESP_LOGI(TAG, "[PCA-INIT] device added @0x%02X", PCA9685_ADDR);

    esp_err_t pr = i2c_master_probe(bus, PCA9685_ADDR, 100);
    ESP_LOGI(TAG, "[PCA-INIT] probe rc=%s", esp_err_to_name(pr));
    if (pr != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 not ACKing at 0x%02X", PCA9685_ADDR);
        return ESP_ERR_NOT_FOUND;
    }

    /* Snapshot what the chip looks like BEFORE we touch it. If MODE1
     * already reads AI=1 or OFF ticks are nonzero, it means a prior
     * firmware left it configured — the "stateful bug" we're hunting. */
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) s_logical_pos_deg[i] = 90;
    i2c_bus_scan("boot-pre");
    pca_dump_state("boot-pre");

    ESP_ERROR_CHECK(pca_program_mode1_and_prescale());
    pca_dump_state("boot-post");
    pca_dump_state("post-init-return");
    return ESP_OK;
}

/* Verify MODE1 still has AI=1. If the chip looks like it's been power-cycled
 * (MODE1 lost the AI bit, usually reads back as 0x01 = POR default), re-run
 * the wake sequence. Returns the final MODE1 reading it observed (post-recovery
 * if recovery ran, pre-check otherwise). Must be called with s_pca_mutex held. */
static uint8_t pca_recover_if_drifted(void)
{
    uint8_t m1 = 0xFF;
    uint8_t reg = PCA9685_MODE1;
    esp_err_t rr = i2c_master_transmit_receive(s_pca, &reg, 1, &m1, 1, 500);
    if (rr != ESP_OK) {
        ESP_LOGW(TAG, "PCA9685 MODE1 read failed: %s", esp_err_to_name(rr));
        return 0xFF;
    }
    if ((m1 & 0x20) == 0) {
        ESP_LOGW(TAG, "PCA9685 MODE1=0x%02X (AI=0) — reprogramming", m1);
        esp_err_t r = pca_program_mode1_and_prescale();
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "PCA9685 recovery failed: %s", esp_err_to_name(r));
            return m1;
        }
        /* Confirm the reprogram actually stuck. */
        uint8_t m1b = 0xFF;
        i2c_master_transmit_receive(s_pca, &reg, 1, &m1b, 1, 500);
        ESP_LOGW(TAG, "PCA9685 post-recovery MODE1=0x%02X (expect 0x20)", m1b);
        pca_dump_state("recover");
        return m1b;
    }
    return m1;
}

static void servo_write(int logical_ch, int deg)
{
    if (logical_ch < 0 || logical_ch >= SESAME_SERVO_COUNT) return;
    if (deg < 0)   deg = 0;
    if (deg > 180) deg = 180;
    /* Hip (shoulder) servos — logical 0..3 (R1 R2 L1 L2) — bind against
     * the body at the extremes and stall; clamp to a safe band. Per-servo
     * overrides tighten the floor/ceiling where the joint hits earlier:
     *   R1 (ch 0): lo 80 (binds low)
     *   L1 (ch 2): hi 100 (binds high)
     */
    if (logical_ch <= 3) {
        int lo = (logical_ch == 0) ? 80 : 60;
        int hi = (logical_ch == 2) ? 100 : 120;
        if (deg < lo) deg = lo;
        if (deg > hi) deg = hi;
    }
    /* Knee servos — logical 4..7 (R4 R3 L3 L4) — keep a small margin off
     * the mechanical endstops so the gears don't strain. */
    else {
        if (deg < 5)   deg = 5;
        if (deg > 175) deg = 175;
    }
    uint8_t phys = s_logical_to_physical[logical_ch];
    if (xSemaphoreTake(s_pca_mutex, portMAX_DELAY) == pdTRUE) {
        uint16_t ticks = deg_to_ticks(deg);
        uint8_t m1_before = pca_recover_if_drifted();
        esp_err_t r = pca_set_pwm(phys, 0, ticks);
        /* Also read MODE1 right after the LED-burst to catch anyone
         * clobbering the chip between recover and write. */
        uint8_t m1_after = 0xFF;
        uint8_t reg = PCA9685_MODE1;
        i2c_master_transmit_receive(s_pca, &reg, 1, &m1_after, 1, 500);
        ESP_LOGI(TAG, "servo %d (phys %d) deg=%d ticks=%u MODE1 %02X->%02X write=%s",
                 logical_ch, phys, deg, (unsigned)ticks,
                 m1_before, m1_after, esp_err_to_name(r));
        if (r == ESP_OK) {
            s_logical_pos_deg[logical_ch] = deg;
        }
        xSemaphoreGive(s_pca_mutex);
    }
}

static int servo_logical_from_name(const char *name)
{
    if (!name) return -1;
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) {
        if (strcasecmp(name, s_logical_name[i]) == 0) return i;
    }
    return -1;
}

/* STAND pose — same angles as the original Sesame firmware. Hip clamps cap
 * R1=135→120, R2=45→60, L1=45→60, L2=135→120 so the actual landed pose is
 * a safer approximation of the original 135/45 splay. Knees reach 0/180
 * modulo the 5..175 clamp. Logical order: R1 R2 L1 L2 R4 R3 L3 L4. */
static const int STAND_ANGLES[SESAME_SERVO_COUNT] = {
    135, 45, 45, 135,   /* hips: R1, R2, L1, L2 */
      0, 180,  0, 180,  /* knees: R4, R3, L3, L4 */
};

/* Move a logical servo from its current (clamped) position to `target` over
 * `ms` ms, interpolating in ~20 ms frames (one PWM period). Back-to-back
 * HTTP writes to the same servo at ~30ms spacing judder — a servo can't
 * physically chase three commands landing inside one PWM period — so every
 * HTTP handler path goes through this with a non-zero default ms. ms<=0
 * falls back to an instant write. */
static void servo_write_slow(int logical_ch, int target, int ms)
{
    if (logical_ch < 0 || logical_ch >= SESAME_SERVO_COUNT) return;
    if (target < 0)   target = 0;
    if (target > 180) target = 180;
    if (ms <= 0) { servo_write(logical_ch, target); return; }

    int start = s_logical_pos_deg[logical_ch];
    int steps = ms / 20;
    if (steps < 1) steps = 1;
    for (int i = 1; i <= steps; i++) {
        int a = start + ((target - start) * i) / steps;
        servo_write(logical_ch, a);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ============================================================ */
/*  Pose/gait library (shared with isolation/servo_wifi harness) */
/* ============================================================ */

/* Hook required by sequences.c: logical channel 0..7 at angle 0..180. */
void setServoAngle(uint8_t logical_ch, int angle)
{
    servo_write((int)logical_ch, angle);
}

/* Hook required by sequences.c: sleep ms, service any background work.
 * No face animation on this board; plain delay. */
void delayWithFace(uint32_t ms)
{
    if (!ms) return;
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static SemaphoreHandle_t s_motion_wake;

static void motion_task(void *arg)
{
    (void)arg;
    while (1) {
        if (g_current_motion == MOTION_IDLE) {
            xSemaphoreTake(s_motion_wake, portMAX_DELAY);
            continue;
        }
        int m = g_current_motion;
        ESP_LOGI(TAG, "motion start: %s", sesame_motion_names[m]);
        sesame_run_motion(m);
        ESP_LOGI(TAG, "motion end:   %s", sesame_motion_names[m]);
        if (g_current_motion == m) g_current_motion = MOTION_IDLE;
    }
}

static void motion_set(int new_motion)
{
    g_current_motion = new_motion;
    xSemaphoreGive(s_motion_wake);
}

/* ============================================================ */
/*  Stereo mic — always-on ring in PSRAM                        */
/* ============================================================ */

#define MIC_SAMPLE_RATE     16000
#define MIC_CHANNELS        2
#define MIC_BITS            32
#define MIC_GAIN_DB         42
#define MIC_FRAMES_PER_READ 256
#define MIC_RING_SECS       3
#define MIC_RING_FRAMES     (MIC_SAMPLE_RATE * MIC_RING_SECS)

static esp_codec_dev_handle_t s_rec = NULL;
static SemaphoreHandle_t s_mic_lock = NULL;
/* When the speaker is active we pause the mic reader task — the duplex
 * codec can't safely open the speaker while the mic DMA is running at
 * a different format. The reader task waits on this binary semaphore
 * each loop; the /beep handler takes it, beeps, and gives it back. */
static SemaphoreHandle_t s_mic_active_sem = NULL;
static volatile bool s_mic_paused = false;

static int16_t  *s_mic_ring = NULL;
static uint32_t  s_mic_write = 0;
static uint64_t  s_mic_total = 0;

static int32_t s_peak_24[2] = {0, 0};
static double  s_rms_24[2]  = {0, 0};
static uint32_t s_mic_seq  = 0;
static int64_t  s_mic_updated_us = 0;

static esp_err_t mic_open(void)
{
    s_rec = bsp_audio_codec_microphone_init();
    if (!s_rec) { ESP_LOGE(TAG, "mic init returned NULL"); return ESP_FAIL; }
    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = MIC_BITS,
        .channel         = MIC_CHANNELS,
        .sample_rate     = MIC_SAMPLE_RATE,
    };
    esp_err_t err = esp_codec_dev_set_in_gain(s_rec, (float)MIC_GAIN_DB);
    if (err != ESP_OK) ESP_LOGW(TAG, "set_in_gain: 0x%x (continuing)", err);
    ESP_ERROR_CHECK(esp_codec_dev_open(s_rec, &fs));
    ESP_LOGI(TAG, "mic open: %d Hz / %dch / %d-bit, gain=%d dB",
             MIC_SAMPLE_RATE, MIC_CHANNELS, MIC_BITS, MIC_GAIN_DB);

    const size_t ring_bytes = (size_t)MIC_RING_FRAMES * MIC_CHANNELS * sizeof(int16_t);
    s_mic_ring = heap_caps_malloc(ring_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_mic_ring) { ESP_LOGE(TAG, "mic ring alloc failed"); return ESP_ERR_NO_MEM; }
    memset(s_mic_ring, 0, ring_bytes);
    return ESP_OK;
}

static void mic_reader_task(void *arg)
{
    (void)arg;
    const size_t dma_bytes = (size_t)MIC_FRAMES_PER_READ * sizeof(int32_t) * MIC_CHANNELS;
    int32_t *dma = heap_caps_malloc(dma_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!dma) { ESP_LOGE(TAG, "mic dma alloc fail"); vTaskDelete(NULL); return; }

    const int reports_per = (MIC_SAMPLE_RATE / MIC_FRAMES_PER_READ) / 2;
    int acc = 0;
    double sumsq[2] = {0, 0};
    int32_t peak[2] = {0, 0};
    uint64_t accum = 0;
    bool first_report_after_open = true;

    while (1) {
        /* Honour the "paused for beep" gate. When s_mic_paused flips true,
         * the /beep handler takes s_mic_active_sem; we block here on the
         * same semaphore until it's given back. */
        if (s_mic_paused) {
            xSemaphoreTake(s_mic_active_sem, portMAX_DELAY);
            xSemaphoreGive(s_mic_active_sem);
            first_report_after_open = true;
            acc = 0; sumsq[0]=sumsq[1]=0; peak[0]=peak[1]=0; accum=0;
        }

        esp_err_t err = esp_codec_dev_read(s_rec, dma, dma_bytes);
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (xSemaphoreTake(s_mic_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            uint32_t w = s_mic_write;
            for (int i = 0; i < MIC_FRAMES_PER_READ; i++) {
                int32_t L32 = dma[i * 2 + 0];
                int32_t R32 = dma[i * 2 + 1];
                s_mic_ring[w * 2 + 0] = (int16_t)(L32 >> 16);
                s_mic_ring[w * 2 + 1] = (int16_t)(R32 >> 16);
                w = (w + 1) % MIC_RING_FRAMES;
                int32_t L24 = L32 >> 8, R24 = R32 >> 8;
                int32_t aL = L24<0?-L24:L24, aR = R24<0?-R24:R24;
                if (aL > peak[0]) peak[0] = aL;
                if (aR > peak[1]) peak[1] = aR;
                sumsq[0] += (double)L24 * (double)L24;
                sumsq[1] += (double)R24 * (double)R24;
            }
            s_mic_write = w;
            s_mic_total += MIC_FRAMES_PER_READ;
            accum += MIC_FRAMES_PER_READ;
            xSemaphoreGive(s_mic_lock);
        }
        if (++acc >= reports_per) {
            /* Discard the first report after an open — codec-init click. */
            if (!first_report_after_open) {
                double rms[2] = {
                    accum > 0 ? sqrt(sumsq[0] / (double)accum) : 0.0,
                    accum > 0 ? sqrt(sumsq[1] / (double)accum) : 0.0,
                };
                if (xSemaphoreTake(s_mic_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
                    s_peak_24[0] = peak[0]; s_peak_24[1] = peak[1];
                    s_rms_24[0] = rms[0];  s_rms_24[1] = rms[1];
                    s_mic_seq++;
                    s_mic_updated_us = esp_timer_get_time();
                    xSemaphoreGive(s_mic_lock);
                }
            }
            first_report_after_open = false;
            acc = 0; sumsq[0]=sumsq[1]=0; peak[0]=peak[1]=0; accum=0;
        }
    }
}

/* ============================================================ */
/*  Speaker /beep  (mic-paused, amp gated by io expander)       */
/* ============================================================ */

#define SPK_SAMPLE_RATE  24000
#define SPK_FRAME        512

static int16_t s_beep_buf[SPK_FRAME * 2];  /* static BSS; NEVER malloc'd */

static void beep_play(int freq_hz, int ms, int vol)
{
    esp_io_expander_handle_t ioe = bsp_get_io_expander_handle();
    esp_codec_dev_handle_t spk = bsp_audio_codec_speaker_init();
    if (!spk) { ESP_LOGE(TAG, "spk init NULL"); return; }
    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel = 2,
        .sample_rate = SPK_SAMPLE_RATE,
    };
    if (esp_codec_dev_open(spk, &fs) != ESP_OK) { ESP_LOGE(TAG, "spk open failed"); return; }
    if (vol < 0) vol = 0;
    if (vol > 100) vol = 100;
    esp_codec_dev_set_out_vol(spk, vol);

    if (ioe) esp_io_expander_set_level(ioe, IO_EXPANDER_PIN_NUM_4, 1);
    /* NS4150B pre-roll silence so the first cycle isn't swallowed. */
    memset(s_beep_buf, 0, sizeof(s_beep_buf));
    esp_codec_dev_write(spk, s_beep_buf, sizeof(s_beep_buf));
    vTaskDelay(pdMS_TO_TICKS(30));

    const int total_frames = (SPK_SAMPLE_RATE * ms) / 1000;
    const double step = 2.0 * M_PI * (double)freq_hz / (double)SPK_SAMPLE_RATE;
    double phase = 0.0;
    int left = total_frames;
    const int amp = 6000;    /* conservative; pair with vol for loudness */
    while (left > 0) {
        int n = left < SPK_FRAME ? left : SPK_FRAME;
        for (int i = 0; i < n; i++) {
            int16_t s = (int16_t)(sin(phase) * amp);
            s_beep_buf[2*i + 0] = s;
            s_beep_buf[2*i + 1] = s;
            phase += step;
            if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
        }
        esp_codec_dev_write(spk, s_beep_buf, n * 2 * sizeof(int16_t));
        left -= n;
    }
    /* Tail-drain silence so the last cycle makes it through. */
    memset(s_beep_buf, 0, sizeof(s_beep_buf));
    esp_codec_dev_write(spk, s_beep_buf, sizeof(s_beep_buf));
    vTaskDelay(pdMS_TO_TICKS(50));

    if (ioe) esp_io_expander_set_level(ioe, IO_EXPANDER_PIN_NUM_4, 0);
    esp_codec_dev_close(spk);
}

/* ============================================================ */
/*  Sonar — US-100 on UART1 (IO43 TX / IO44 RX)                 */
/* ============================================================ */

#define SONAR_UART        UART_NUM_1
#define SONAR_PIN_TX      GPIO_NUM_43
#define SONAR_PIN_RX      GPIO_NUM_44
#define SONAR_BAUD        9600
#define SONAR_PERIOD_MS   100
#define SONAR_TIMEOUT_MS  150
#define SONAR_MAX_MM      4500
#define SONAR_RING_LEN    64

typedef struct {
    int64_t t_ms;
    int16_t mm;   /* -1 timeout, -2 short, -3 driver err */
} sonar_sample_t;

static sonar_sample_t s_sonar_ring[SONAR_RING_LEN];
static uint32_t s_sonar_write = 0;
static uint64_t s_sonar_total = 0;
static SemaphoreHandle_t s_sonar_lock = NULL;

static int sonar_read_mm(void)
{
    uint8_t cmd = 0x55;
    uart_flush_input(SONAR_UART);
    uart_write_bytes(SONAR_UART, &cmd, 1);
    uint8_t buf[2] = {0, 0};
    int n = uart_read_bytes(SONAR_UART, buf, 2, pdMS_TO_TICKS(SONAR_TIMEOUT_MS));
    if (n < 0)  return -3;
    if (n == 0) return -1;
    if (n == 1) return -2;
    int mm = ((int)buf[0] << 8) | buf[1];
    if (mm <= 0 || mm > SONAR_MAX_MM) return -2;
    return mm;
}

static void sonar_task(void *arg)
{
    (void)arg;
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
    ESP_ERROR_CHECK(uart_set_pin(SONAR_UART, SONAR_PIN_TX, SONAR_PIN_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    vTaskDelay(pdMS_TO_TICKS(200));
    ESP_LOGI(TAG, "sonar UART1 ready: TX=IO%d RX=IO%d", SONAR_PIN_TX, SONAR_PIN_RX);

    while (1) {
        int mm = sonar_read_mm();
        int64_t t_ms = esp_timer_get_time() / 1000;
        if (xSemaphoreTake(s_sonar_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            s_sonar_ring[s_sonar_write].t_ms = t_ms;
            s_sonar_ring[s_sonar_write].mm = (int16_t)mm;
            s_sonar_write = (s_sonar_write + 1) % SONAR_RING_LEN;
            s_sonar_total++;
            xSemaphoreGive(s_sonar_lock);
        }
        vTaskDelay(pdMS_TO_TICKS(SONAR_PERIOD_MS));
    }
}

/* ============================================================ */
/*  Battery — CH32V003 ADC reg 0x06, calibrated 2-point         */
/* ============================================================ */

/* mv = round(26.15 * raw) - 6961, from Mike's 2-point fit
 * (raw=396, 3400 mV) + (raw=422, 4080 mV). */
static int battery_raw_to_mv(uint16_t raw)
{
    /* integer form: mv = (raw * 2615 - 696100) / 100 */
    int32_t num = (int32_t)raw * 2615 - 696100;
    return (int)(num / 100);
}

static const char *battery_state_from_raw(uint16_t raw)
{
    if (raw >= 425) return "full";
    if (raw >= 395) return "normal";
    if (raw >= 383) return "warn";
    return "critical";
}

static volatile uint16_t s_bat_raw = 0;
static volatile int      s_bat_mv  = 0;
static volatile uint32_t s_bat_seq = 0;

static void battery_task(void *arg)
{
    (void)arg;
    while (1) {
        uint16_t raw = bsp_get_io_expander_adc();
        s_bat_raw = raw;
        s_bat_mv  = battery_raw_to_mv(raw);
        s_bat_seq++;
        if (raw < 383) {
            ESP_LOGW(TAG, "battery CRITICAL raw=%u mv=%d — consider shutdown",
                     raw, s_bat_mv);
            /* No forced shutdown yet: the host will decide. Could soft-brick
             * here later if left unsupervised. */
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/* ============================================================ */
/*  HTTP helpers                                                */
/* ============================================================ */

static esp_err_t send_text(httpd_req_t *req, int code, const char *body)
{
    httpd_resp_set_status(req,
        code == 200 ? "200 OK" :
        code == 400 ? "400 Bad Request" :
        code == 404 ? "404 Not Found" :
        code == 409 ? "409 Conflict" : "500 Internal Server Error");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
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

/* ============================================================ */
/*  Camera routes                                               */
/* ============================================================ */

static esp_err_t h_stream(httpd_req_t *req)
{
    httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    char part_hdr[64];
    esp_err_t res = ESP_OK;
    while (res == ESP_OK) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { res = ESP_FAIL; break; }
        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            int hlen = snprintf(part_hdr, sizeof(part_hdr), STREAM_PART, (unsigned)fb->len);
            res = httpd_resp_send_chunk(req, part_hdr, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        }
        esp_camera_fb_return(fb);
    }
    return res;
}

static esp_err_t h_capture(httpd_req_t *req)
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { httpd_resp_send_500(req); return ESP_FAIL; }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    return res;
}

/* ============================================================ */
/*  Mic routes                                                  */
/* ============================================================ */

static esp_err_t h_mic(httpd_req_t *req)
{
    int32_t peak[2]; double rms[2]; uint32_t seq; int64_t age_ms;
    if (xSemaphoreTake(s_mic_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        httpd_resp_send_500(req); return ESP_FAIL;
    }
    peak[0] = s_peak_24[0]; peak[1] = s_peak_24[1];
    rms[0]  = s_rms_24[0];  rms[1]  = s_rms_24[1];
    seq = s_mic_seq;
    age_ms = (esp_timer_get_time() - s_mic_updated_us) / 1000;
    xSemaphoreGive(s_mic_lock);

    const double fs = (double)(1 << 23);
    double pdB[2], rdB[2];
    for (int ch = 0; ch < 2; ch++) {
        pdB[ch] = peak[ch] > 0 ? 20.0 * log10((double)peak[ch] / fs) : -120.0;
        rdB[ch] = rms[ch]  > 0 ? 20.0 * log10(rms[ch] / fs)         : -120.0;
    }
    char body[320];
    int n = snprintf(body, sizeof(body),
        "{\"seq\":%u,\"age_ms\":%lld,\"sample_rate\":%d,\"channels\":%d,\"bits\":%d,"
        "\"L\":{\"peak\":%ld,\"peak_dbfs\":%.1f,\"rms\":%.0f,\"rms_dbfs\":%.1f},"
        "\"R\":{\"peak\":%ld,\"peak_dbfs\":%.1f,\"rms\":%.0f,\"rms_dbfs\":%.1f}}\n",
        (unsigned)seq, (long long)age_ms,
        MIC_SAMPLE_RATE, MIC_CHANNELS, MIC_BITS,
        (long)peak[0], pdB[0], rms[0], rdB[0],
        (long)peak[1], pdB[1], rms[1], rdB[1]);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, body, n);
}

static esp_err_t h_wav(httpd_req_t *req)
{
    if (!s_mic_ring) {
        return send_text(req, 500, "no mic ring\n");
    }
    char ch = 'M';
    int secs = 1;
    char qbuf[32], val[8];
    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen > 0 && qlen < sizeof(qbuf)) {
        if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) == ESP_OK) {
            if (httpd_query_key_value(qbuf, "ch", val, sizeof(val)) == ESP_OK) {
                if (val[0]=='L'||val[0]=='l') ch='L';
                else if (val[0]=='R'||val[0]=='r') ch='R';
                else ch='M';
            }
            if (httpd_query_key_value(qbuf, "secs", val, sizeof(val)) == ESP_OK) {
                secs = atoi(val);
            }
        }
    }
    if (secs < 1) secs = 1;
    if (secs > MIC_RING_SECS) secs = MIC_RING_SECS;
    uint32_t n_frames = (uint32_t)secs * MIC_SAMPLE_RATE;

    if (xSemaphoreTake(s_mic_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return send_text(req, 500, "mic busy\n");
    }
    uint32_t write = s_mic_write;
    uint64_t total = s_mic_total;
    xSemaphoreGive(s_mic_lock);

    if ((uint64_t)n_frames > total) n_frames = (uint32_t)total;
    uint32_t start = (write + MIC_RING_FRAMES - n_frames) % MIC_RING_FRAMES;
    uint32_t data_bytes = n_frames * sizeof(int16_t);

    uint8_t hdr[44]; memset(hdr, 0, sizeof(hdr));
    uint32_t total_sz = data_bytes + 36;
    memcpy(hdr, "RIFF", 4);
    hdr[4]=(uint8_t)total_sz; hdr[5]=(uint8_t)(total_sz>>8);
    hdr[6]=(uint8_t)(total_sz>>16); hdr[7]=(uint8_t)(total_sz>>24);
    memcpy(hdr+8, "WAVEfmt ", 8);
    hdr[16]=16; hdr[20]=1; hdr[22]=1;
    uint32_t sr = MIC_SAMPLE_RATE;
    hdr[24]=(uint8_t)sr; hdr[25]=(uint8_t)(sr>>8);
    hdr[26]=(uint8_t)(sr>>16); hdr[27]=(uint8_t)(sr>>24);
    uint32_t br = sr*2;
    hdr[28]=(uint8_t)br; hdr[29]=(uint8_t)(br>>8);
    hdr[30]=(uint8_t)(br>>16); hdr[31]=(uint8_t)(br>>24);
    hdr[32]=2; hdr[33]=0; hdr[34]=16; hdr[35]=0;
    memcpy(hdr+36, "data", 4);
    hdr[40]=(uint8_t)data_bytes; hdr[41]=(uint8_t)(data_bytes>>8);
    hdr[42]=(uint8_t)(data_bytes>>16); hdr[43]=(uint8_t)(data_bytes>>24);

    httpd_resp_set_type(req, "audio/wav");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    char cd[64];
    snprintf(cd, sizeof(cd), "attachment; filename=\"mic-%c-%ds.wav\"", ch, secs);
    httpd_resp_set_hdr(req, "Content-Disposition", cd);
    if (httpd_resp_send_chunk(req, (const char *)hdr, sizeof(hdr)) != ESP_OK) return ESP_FAIL;

    const uint32_t CHUNK = 1024;
    int16_t out[CHUNK];
    uint32_t sent = 0;
    while (sent < n_frames) {
        uint32_t take = n_frames - sent;
        if (take > CHUNK) take = CHUNK;
        for (uint32_t i = 0; i < take; i++) {
            uint32_t idx = (start + sent + i) % MIC_RING_FRAMES;
            int16_t L = s_mic_ring[idx*2 + 0];
            int16_t R = s_mic_ring[idx*2 + 1];
            int32_t v;
            if (ch == 'L')      v = L;
            else if (ch == 'R') v = R;
            else                v = ((int32_t)L + (int32_t)R) / 2;
            if (v > INT16_MAX) v = INT16_MAX;
            if (v < INT16_MIN) v = INT16_MIN;
            out[i] = (int16_t)v;
        }
        if (httpd_resp_send_chunk(req, (const char *)out, take*sizeof(int16_t)) != ESP_OK) return ESP_FAIL;
        sent += take;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

/* ============================================================ */
/*  Beep route                                                  */
/* ============================================================ */

static esp_err_t h_beep(httpd_req_t *req)
{
    int freq = 1000, ms = 150, vol = 25;
    char val[16];
    if (query_arg(req, "freq", val, sizeof(val))) freq = atoi(val);
    if (query_arg(req, "ms",   val, sizeof(val))) ms   = atoi(val);
    if (query_arg(req, "vol",  val, sizeof(val))) vol  = atoi(val);
    if (freq < 50)   freq = 50;
    if (freq > 8000) freq = 8000;
    if (ms < 20)     ms = 20;
    if (ms > 3000)   ms = 3000;

    /* Pause the mic reader task. */
    s_mic_paused = true;
    xSemaphoreTake(s_mic_active_sem, portMAX_DELAY);
    /* Give the reader a moment to notice and park. */
    vTaskDelay(pdMS_TO_TICKS(20));

    beep_play(freq, ms, vol);

    /* Resume the mic reader. */
    xSemaphoreGive(s_mic_active_sem);
    s_mic_paused = false;

    char body[96];
    snprintf(body, sizeof(body), "beep freq=%d ms=%d vol=%d\n", freq, ms, vol);
    return send_text(req, 200, body);
}

/* ============================================================ */
/*  Sonar routes                                                */
/* ============================================================ */

static esp_err_t h_sonar(httpd_req_t *req)
{
    int64_t t_ms = 0; int mm = 0; uint64_t total = 0;
    if (xSemaphoreTake(s_sonar_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        httpd_resp_send_500(req); return ESP_FAIL;
    }
    total = s_sonar_total;
    if (total > 0) {
        uint32_t last = (s_sonar_write + SONAR_RING_LEN - 1) % SONAR_RING_LEN;
        t_ms = s_sonar_ring[last].t_ms;
        mm   = s_sonar_ring[last].mm;
    }
    xSemaphoreGive(s_sonar_lock);
    char body[128];
    int n = snprintf(body, sizeof(body),
        "{\"seq\":%llu,\"t_ms\":%lld,\"mm\":%d,\"max_mm\":%d}\n",
        (unsigned long long)total, (long long)t_ms, mm, SONAR_MAX_MM);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, body, n);
}

static esp_err_t h_sonar_history(httpd_req_t *req)
{
    sonar_sample_t snap[SONAR_RING_LEN];
    uint32_t count;
    if (xSemaphoreTake(s_sonar_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        httpd_resp_send_500(req); return ESP_FAIL;
    }
    count = (s_sonar_total < SONAR_RING_LEN) ? (uint32_t)s_sonar_total : SONAR_RING_LEN;
    uint32_t start = (s_sonar_total < SONAR_RING_LEN) ? 0 : s_sonar_write;
    for (uint32_t i = 0; i < count; i++) snap[i] = s_sonar_ring[(start+i) % SONAR_RING_LEN];
    uint64_t total = s_sonar_total;
    xSemaphoreGive(s_sonar_lock);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    char buf[128];
    int n = snprintf(buf, sizeof(buf),
        "{\"seq\":%llu,\"max_mm\":%d,\"samples\":[",
        (unsigned long long)total, SONAR_MAX_MM);
    if (httpd_resp_send_chunk(req, buf, n) != ESP_OK) return ESP_FAIL;
    for (uint32_t i = 0; i < count; i++) {
        n = snprintf(buf, sizeof(buf), "%s{\"t_ms\":%lld,\"mm\":%d}",
                     i==0?"":",", (long long)snap[i].t_ms, (int)snap[i].mm);
        if (httpd_resp_send_chunk(req, buf, n) != ESP_OK) return ESP_FAIL;
    }
    const char *tail = "]}\n";
    if (httpd_resp_send_chunk(req, tail, strlen(tail)) != ESP_OK) return ESP_FAIL;
    return httpd_resp_send_chunk(req, NULL, 0);
}

/* ============================================================ */
/*  Servo routes                                                */
/* ============================================================ */

static esp_err_t h_servo_list(httpd_req_t *req)
{
    char body[512];
    int off = 0;
    off += snprintf(body+off, sizeof(body)-off, "[");
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) {
        off += snprintf(body+off, sizeof(body)-off,
            "%s{\"logical\":%d,\"name\":\"%s\",\"phys\":%u,\"deg\":%d}",
            i?",":"", i, s_logical_name[i],
            (unsigned)s_logical_to_physical[i], s_logical_pos_deg[i]);
    }
    off += snprintf(body+off, sizeof(body)-off, "]\n");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, body, off);
}

static esp_err_t h_servo_get(httpd_req_t *req)
{
    char v[16];
    if (!query_arg(req, "ch", v, sizeof(v))) return send_text(req, 400, "need ch\n");
    int ch;
    if (isalpha((unsigned char)v[0])) {
        ch = servo_logical_from_name(v);
        if (ch < 0) return send_text(req, 400, "unknown servo name\n");
    } else {
        ch = atoi(v);
    }
    if (!query_arg(req, "deg", v, sizeof(v))) return send_text(req, 400, "need deg\n");
    int deg = atoi(v);
    /* Default to a slow-ish interpolated move so back-to-back HTTP calls
     * actually travel instead of juddering. Explicit ms=0 still writes
     * instantly. */
    int ms = 400;
    if (query_arg(req, "ms", v, sizeof(v))) ms = atoi(v);
    if (ms < 0)     ms = 0;
    if (ms > 10000) ms = 10000;
    if (ch < 0 || ch >= SESAME_SERVO_COUNT) return send_text(req, 400, "ch out of range\n");
    servo_write_slow(ch, deg, ms);
    char body[112];
    snprintf(body, sizeof(body), "%s (logical %d, phys %u) <- %d deg over %d ms\n",
             s_logical_name[ch], ch, (unsigned)s_logical_to_physical[ch], deg, ms);
    return send_text(req, 200, body);
}

/* POST /servos with JSON like {"R1":90,"L2":45} — minimal non-JSON-lib parser.
 * Keys: logical names (R1/R2/L1/L2/R4/R3/L3/L4) OR decimal indices 0..7.
 * Values: integer degrees.
 * Optional ?ms=N query string interpolates each servo to its target over
 * N ms (default 400 — see h_servo_get). ms=0 writes instantly. */
static esp_err_t h_servos_bulk(httpd_req_t *req)
{
    char v[16];
    int ms = 400;
    if (query_arg(req, "ms", v, sizeof(v))) ms = atoi(v);
    if (ms < 0)     ms = 0;
    if (ms > 10000) ms = 10000;

    char buf[512];
    int total = 0, n;
    while ((n = httpd_req_recv(req, buf+total, sizeof(buf)-1-total)) > 0) {
        total += n;
        if (total >= (int)sizeof(buf)-1) break;
    }
    if (total <= 0) return send_text(req, 400, "empty body\n");
    buf[total] = 0;

    int applied = 0;
    char *p = buf;
    while (*p) {
        while (*p && !isalnum((unsigned char)*p) && *p != '"' && *p != '-') p++;
        if (!*p) break;
        /* Key: optional quote, then alnum run. */
        if (*p == '"') p++;
        char *kstart = p;
        while (*p && (isalnum((unsigned char)*p))) p++;
        char ksave = *p; *p = 0;
        char *key = kstart;
        char kbuf[16]; strncpy(kbuf, key, sizeof(kbuf)-1); kbuf[sizeof(kbuf)-1]=0;
        *p = ksave;
        if (*p == '"') p++;
        /* Skip to ':' */
        while (*p && *p != ':') p++;
        if (!*p) break;
        p++; /* past ':' */
        while (*p && isspace((unsigned char)*p)) p++;
        char *vstart = p;
        if (*p == '-') p++;
        while (*p && isdigit((unsigned char)*p)) p++;
        char vsave = *p; *p = 0;
        int deg = atoi(vstart);
        *p = vsave;

        int ch = -1;
        if (kbuf[0] && isalpha((unsigned char)kbuf[0])) {
            ch = servo_logical_from_name(kbuf);
        } else {
            ch = atoi(kbuf);
            if (ch < 0 || ch >= SESAME_SERVO_COUNT) ch = -1;
        }
        if (ch >= 0) {
            servo_write_slow(ch, deg, ms);
            applied++;
        }
        /* Skip to next comma or end. */
        while (*p && *p != ',') p++;
        if (*p == ',') p++;
    }
    char body[64];
    snprintf(body, sizeof(body), "{\"applied\":%d}\n", applied);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, body, strlen(body));
}

/* GET /center            → all 8 servos to 90° (hip-centered neutral)
 * GET /center?pose=stand  → boot STAND pose (safer resting pose)
 * GET /center?ms=N        → interpolate over N ms (default 400; 0 = instant) */
static esp_err_t h_servo_center(httpd_req_t *req)
{
    char v[16];
    int ms = 400;
    if (query_arg(req, "ms", v, sizeof(v))) ms = atoi(v);
    if (ms < 0)     ms = 0;
    if (ms > 10000) ms = 10000;

    bool stand = false;
    if (query_arg(req, "pose", v, sizeof(v))) {
        stand = (strcasecmp(v, "stand") == 0);
    }

    if (stand) {
        for (int i = 0; i < SESAME_SERVO_COUNT; i++) {
            servo_write_slow(i, STAND_ANGLES[i], ms);
        }
        return send_text(req, 200, "moved all 8 servos to STAND pose\n");
    }

    for (int i = 0; i < SESAME_SERVO_COUNT; i++) {
        servo_write_slow(i, 90, ms);
    }
    return send_text(req, 200, "centered all 8 servos to 90\n");
}

/* /pose?name=wave  — dispatch a named motion from sequences.c.
 * /pose?name=list  — list available names.
 * /pose?name=stop  — return to idle. */
static esp_err_t h_pose(httpd_req_t *req)
{
    char v[32];
    if (!query_arg(req, "name", v, sizeof(v))) {
        return send_text(req, 400, "usage: /pose?name=<wave|dance|walk|...|list|stop>\n");
    }
    if (strcasecmp(v, "list") == 0) {
        char buf[768];
        int off = 0;
        for (int i = 0; i < MOTION_COUNT; i++) {
            int n = snprintf(buf + off, sizeof(buf) - off, "%s\n", sesame_motion_names[i]);
            if (n < 0 || n >= (int)(sizeof(buf) - off)) break;
            off += n;
        }
        return send_text(req, 200, buf);
    }
    if (strcasecmp(v, "stop") == 0 || strcasecmp(v, "idle") == 0) {
        motion_set(MOTION_IDLE);
        return send_text(req, 200, "idle\n");
    }
    int m = sesame_motion_from_name(v);
    if (m < 0) {
        return send_text(req, 404, "unknown pose; try /pose?name=list\n");
    }
    motion_set(m);
    char reply[64];
    snprintf(reply, sizeof(reply), "running %s\n", sesame_motion_names[m]);
    return send_text(req, 200, reply);
}

/* /diag           — dump PCA9685 state as JSON (and to the serial log).
 * /diag?reset=1   — issue PCA9685 software reset (general-call 0x06),
 *                   then re-run program_mode1_and_prescale, then dump.
 *                   Use when the chip is stuck and plain MODE1 reprogram
 *                   isn't bringing it back.
 * /diag?scan=1    — also walk the I²C bus for ACKing addresses. */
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
         * with zero-width pulses. */
        for (int ch = 0; ch < SESAME_SERVO_COUNT; ch++) {
            uint8_t phys = s_logical_to_physical[ch];
            pca_set_pwm(phys, 0, deg_to_ticks(s_logical_pos_deg[ch]));
        }
    }

    pca_dump_state(do_reset ? "post-reset" : "diag");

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

/* /raw — full PCA9685 state: MODE1, MODE2, PRESCALE, and every LED register
 * from channel 0 through 15 (LED*_ON_L, LED*_ON_H, LED*_OFF_L, LED*_OFF_H).
 * Useful when we suspect the chip is in a half-broken state and MODE1 alone
 * doesn't tell the story. */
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

    /* 64 bytes * ~4 chars each + prelude ~128 => ~400 bytes */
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

/* ============================================================ */
/*  Battery / status / logs / index                             */
/* ============================================================ */

static esp_err_t h_battery(httpd_req_t *req)
{
    uint16_t raw = s_bat_raw;
    int mv = s_bat_mv;
    char body[160];
    int n = snprintf(body, sizeof(body),
        "{\"seq\":%u,\"raw\":%u,\"mv\":%d,\"state\":\"%s\"}\n",
        (unsigned)s_bat_seq, (unsigned)raw, mv, battery_state_from_raw(raw));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, body, n);
}

static esp_err_t h_status(httpd_req_t *req)
{
    wifi_ap_record_t ap; int rssi = 0; char ssid[33] = "";
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        rssi = ap.rssi;
        memcpy(ssid, ap.ssid, sizeof(ap.ssid));
        ssid[32] = 0;
    }
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip = {0};
    char ipstr[20] = "";
    if (netif && esp_netif_get_ip_info(netif, &ip) == ESP_OK) {
        snprintf(ipstr, sizeof(ipstr), "%d.%d.%d.%d",
                 (int)((ip.ip.addr)&0xff), (int)((ip.ip.addr>>8)&0xff),
                 (int)((ip.ip.addr>>16)&0xff), (int)((ip.ip.addr>>24)&0xff));
    }
    const esp_app_desc_t *app = esp_app_get_description();
    int64_t uptime_ms = esp_timer_get_time() / 1000;

    char body[512];
    int n = snprintf(body, sizeof(body),
        "{\"fw\":\"%s\",\"app_version\":\"%s\","
        "\"uptime_ms\":%lld,"
        "\"wifi\":{\"ssid\":\"%s\",\"rssi\":%d,\"ip\":\"%s\"},"
        "\"heap_free\":%u,\"psram_free\":%u,"
        "\"battery\":{\"raw\":%u,\"mv\":%d,\"state\":\"%s\"},"
        "\"sonar_samples\":%llu,\"mic_frames_total\":%llu}\n",
        CONFIG_SESAME_FW_VERSION, app ? app->version : "?",
        (long long)uptime_ms,
        ssid, rssi, ipstr,
        (unsigned)esp_get_free_heap_size(),
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
        (unsigned)s_bat_raw, s_bat_mv, battery_state_from_raw(s_bat_raw),
        (unsigned long long)s_sonar_total,
        (unsigned long long)s_mic_total);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, body, n);
}

static esp_err_t h_logs(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    if (!s_log_lock) return httpd_resp_sendstr(req, "");
    xSemaphoreTake(s_log_lock, portMAX_DELAY);
    uint32_t count = s_log_count;
    uint32_t first = (s_log_count < LOG_LINES) ? 0 : s_log_write;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t idx = (first + i) % LOG_LINES;
        httpd_resp_send_chunk(req, s_log_ring[idx], strlen(s_log_ring[idx]));
    }
    xSemaphoreGive(s_log_lock);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t h_root(httpd_req_t *req)
{
    const char *page =
        "<!doctype html><title>sesame</title>"
        "<body style=\"font-family:monospace;background:#111;color:#eee;padding:1em\">"
        "<h2>sesame full-firmware</h2>"
        "<ul>"
        "<li><a style=\"color:#8cf\" href=\"/status\">/status</a></li>"
        "<li><a style=\"color:#8cf\" href=\"/capture\">/capture</a> (JPEG)</li>"
        "<li><a style=\"color:#8cf\" href=\":81/stream\">:81/stream</a> (MJPEG)</li>"
        "<li><a style=\"color:#8cf\" href=\"/mic\">/mic</a>, "
        "<a style=\"color:#8cf\" href=\"/wav?secs=2&ch=M\">/wav?secs=2&ch=M</a></li>"
        "<li><a style=\"color:#8cf\" href=\"/sonar\">/sonar</a>, "
        "<a style=\"color:#8cf\" href=\"/sonar/history\">/sonar/history</a></li>"
        "<li><a style=\"color:#8cf\" href=\"/servos\">/servos</a>, "
        "<a style=\"color:#8cf\" href=\"/center\">/center</a>, "
        "<code>/servo?ch=R1&deg=90</code></li>"
        "<li><a style=\"color:#8cf\" href=\"/battery\">/battery</a></li>"
        "<li><a style=\"color:#8cf\" href=\"/beep\">/beep</a></li>"
        "<li><a style=\"color:#8cf\" href=\"/logs\">/logs</a></li>"
        "</ul></body>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, page, strlen(page));
}

/* ============================================================ */
/*  HTTP servers                                                */
/* ============================================================ */

static void start_http(void)
{
    /* :81/stream — isolated httpd so a stuck stream can't starve the rest. */
    httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
    scfg.server_port = 81;
    scfg.ctrl_port   = 32769;
    scfg.max_uri_handlers = 4;
    scfg.stack_size  = 8192;
    httpd_handle_t sh = NULL;
    if (httpd_start(&sh, &scfg) == ESP_OK) {
        httpd_uri_t u = { .uri = "/stream", .method = HTTP_GET, .handler = h_stream };
        httpd_register_uri_handler(sh, &u);
        ESP_LOGI(TAG, "stream server on :81/stream");
    } else {
        ESP_LOGW(TAG, "stream server :81 FAILED to start (known wedge; use /capture)");
    }

    httpd_config_t mcfg = HTTPD_DEFAULT_CONFIG();
    mcfg.max_uri_handlers = 24;
    mcfg.stack_size  = 8192;
    mcfg.lru_purge_enable = true;
    mcfg.recv_wait_timeout = 10;
    mcfg.send_wait_timeout = 10;
    httpd_handle_t mh = NULL;
    if (httpd_start(&mh, &mcfg) != ESP_OK) { ESP_LOGE(TAG, "main :80 failed"); return; }

    httpd_uri_t uris[] = {
        { .uri="/",              .method=HTTP_GET,  .handler=h_root },
        { .uri="/status",        .method=HTTP_GET,  .handler=h_status },
        { .uri="/logs",          .method=HTTP_GET,  .handler=h_logs },
        { .uri="/capture",       .method=HTTP_GET,  .handler=h_capture },
        { .uri="/snap",          .method=HTTP_GET,  .handler=h_capture },
        { .uri="/mic",           .method=HTTP_GET,  .handler=h_mic },
        { .uri="/wav",           .method=HTTP_GET,  .handler=h_wav },
        { .uri="/beep",          .method=HTTP_GET,  .handler=h_beep },
        { .uri="/sonar",         .method=HTTP_GET,  .handler=h_sonar },
        { .uri="/sonar/history", .method=HTTP_GET,  .handler=h_sonar_history },
        { .uri="/servos",        .method=HTTP_GET,  .handler=h_servo_list },
        { .uri="/servos",        .method=HTTP_POST, .handler=h_servos_bulk },
        { .uri="/servo",         .method=HTTP_GET,  .handler=h_servo_get },
        { .uri="/center",        .method=HTTP_GET,  .handler=h_servo_center },
        { .uri="/diag",          .method=HTTP_GET,  .handler=h_diag },
        { .uri="/raw",           .method=HTTP_GET,  .handler=h_raw },
        { .uri="/battery",       .method=HTTP_GET,  .handler=h_battery },
        { .uri="/pose",          .method=HTTP_GET,  .handler=h_pose },
    };
    for (size_t i = 0; i < sizeof(uris)/sizeof(uris[0]); i++) {
        httpd_register_uri_handler(mh, &uris[i]);
    }
    ESP_LOGI(TAG, "http :80 up (/, /status, /capture, /mic, /wav, /sonar, /servos, /battery, /beep, /logs)");
}

/* ============================================================ */
/*  app_main                                                    */
/* ============================================================ */

void app_main(void)
{
    s_log_lock = xSemaphoreCreateMutex();
    esp_log_set_vprintf(log_vprintf_tap);

    ESP_LOGI(TAG, "sesame full-firmware starting; fw=%s", CONFIG_SESAME_FW_VERSION);

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* I2C + IO expander first so every downstream peripheral can share them. */
    ESP_ERROR_CHECK(bsp_i2c_init());
    /* can't dump yet — s_pca handle doesn't exist until pca_init */
    ESP_ERROR_CHECK(bsp_io_expander_init());
    ESP_LOGI(TAG, "I2C + CH32V003 up");

    /* DIAGNOSTIC 2026-12-26: skip the boot-time "amp OFF" write.
     * servo_one (which moves the servos) never touches the IO expander.
     * If P4 is actually wired to a servo-rail enable rather than amp-EN
     * on this robot, pulling it low here disables the servos even though
     * the PCA9685 is sending valid PWM. */
    /* esp_io_expander_handle_t ioe = bsp_get_io_expander_handle();
     * if (ioe) esp_io_expander_set_level(ioe, IO_EXPANDER_PIN_NUM_4, 0); */

    /* Servos. */
    s_pca_mutex = xSemaphoreCreateMutex();
    if (pca_init() == ESP_OK) {
        pca_dump_state("after-pca-init");
        ESP_LOGI(TAG, "PCA9685 up; easing into STAND pose");
        for (int i = 0; i < SESAME_SERVO_COUNT; i++) {
            servo_write(i, STAND_ANGLES[i]);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        pca_dump_state("after-stand-loop");
    } else {
        ESP_LOGE(TAG, "PCA9685 init FAILED (continuing without servos)");
    }

    /* Motion worker: idle until /pose?name=… fires. */
    s_motion_wake = xSemaphoreCreateBinary();
    g_current_motion = MOTION_IDLE;
    xTaskCreate(motion_task, "motion", 4096, NULL, 4, NULL);

    /* Mic always-on (no AFE, no wake-word; safe alongside camera). */
    s_mic_lock = xSemaphoreCreateMutex();
    s_mic_active_sem = xSemaphoreCreateBinary();
    xSemaphoreGive(s_mic_active_sem);
    if (mic_open() == ESP_OK) {
        pca_dump_state("after-mic-open");
        xTaskCreatePinnedToCore(mic_reader_task, "mic", 8192, NULL, 7, NULL, 0);
        vTaskDelay(pdMS_TO_TICKS(50));
        pca_dump_state("after-mic-task");
    } else {
        ESP_LOGE(TAG, "mic open FAILED (continuing without audio)");
    }

    /* Camera. */
    if (init_camera() != ESP_OK) {
        ESP_LOGE(TAG, "camera init FAILED (continuing)");
    }
    pca_dump_state("after-camera");

    /* Sonar. */
    s_sonar_lock = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(sonar_task, "sonar", 4096, NULL, 5, NULL, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    pca_dump_state("after-sonar-task");

    /* Battery sampler. */
    xTaskCreate(battery_task, "bat", 4096, NULL, 4, NULL);
    vTaskDelay(pdMS_TO_TICKS(50));
    pca_dump_state("after-battery-task");

    /* Wi-Fi last so the rest is already serviceable when STA associates. */
    ESP_ERROR_CHECK(example_connect());
    pca_dump_state("after-wifi-connect");

    start_http();
    pca_dump_state("after-http-start");

    ESP_LOGI(TAG, "sesame ready");
    pca_dump_state("http-ready");
}
