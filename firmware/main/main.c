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

#define PCA9685_ADDR        0x40
#define PCA9685_MODE1       0x00
#define PCA9685_PRESCALE    0xFE
#define PCA9685_LED0_ON_L   0x06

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
#define SESAME_SERVO_COUNT  8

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

/* Program SLEEP → PRESCALE → WAKE(AI=1). Idempotent; safe to call again
 * at runtime to recover from a lost MODE1 state (e.g. the chip lost power
 * via servo-rail brownout and came back at the POR default of 0x01). */
static esp_err_t pca_program_mode1_and_prescale(void)
{
    esp_err_t r;
    if ((r = pca_write8(PCA9685_MODE1, PCA9685_MODE1_SLEEP)) != ESP_OK) return r;
    uint8_t prescale = (uint8_t)lroundf(25000000.0f / (4096.0f * (float)SERVO_FREQ_HZ)) - 1;
    if ((r = pca_write8(PCA9685_PRESCALE, prescale)) != ESP_OK) return r;
    if ((r = pca_write8(PCA9685_MODE1, PCA9685_MODE1_WAKE)) != ESP_OK) return r;
    vTaskDelay(pdMS_TO_TICKS(5));
    return ESP_OK;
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

    if (i2c_master_probe(bus, PCA9685_ADDR, 100) != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 not ACKing at 0x%02X", PCA9685_ADDR);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_ERROR_CHECK(pca_program_mode1_and_prescale());
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) s_logical_pos_deg[i] = 90;
    return ESP_OK;
}

/* Verify MODE1 still has AI=1. If the chip looks like it's been power-cycled
 * (MODE1 lost the AI bit, usually reads back as 0x01 = POR default), re-run
 * the wake sequence. Must be called with s_pca_mutex held. */
static void pca_recover_if_drifted(void)
{
    uint8_t m1 = 0xFF;
    uint8_t reg = PCA9685_MODE1;
    esp_err_t rr = i2c_master_transmit_receive(s_pca, &reg, 1, &m1, 1, 500);
    if (rr == ESP_OK && (m1 & 0x20) == 0) {
        ESP_LOGW(TAG, "PCA9685 MODE1=0x%02X (AI=0) — reprogramming", m1);
        esp_err_t r = pca_program_mode1_and_prescale();
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "PCA9685 recovery failed: %s", esp_err_to_name(r));
        }
    }
}

static void servo_write(int logical_ch, int deg)
{
    if (logical_ch < 0 || logical_ch >= SESAME_SERVO_COUNT) return;
    if (deg < 0)   deg = 0;
    if (deg > 180) deg = 180;
    uint8_t phys = s_logical_to_physical[logical_ch];
    if (xSemaphoreTake(s_pca_mutex, portMAX_DELAY) == pdTRUE) {
        pca_recover_if_drifted();
        esp_err_t r = pca_set_pwm(phys, 0, deg_to_ticks(deg));
        if (r == ESP_OK) {
            s_logical_pos_deg[logical_ch] = deg;
        } else {
            ESP_LOGW(TAG, "servo %d (phys %d) I2C NAK: %s",
                     logical_ch, phys, esp_err_to_name(r));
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
    if (ch < 0 || ch >= SESAME_SERVO_COUNT) return send_text(req, 400, "ch out of range\n");
    servo_write(ch, deg);
    char body[96];
    snprintf(body, sizeof(body), "%s (logical %d, phys %u) <- %d\n",
             s_logical_name[ch], ch, (unsigned)s_logical_to_physical[ch], deg);
    return send_text(req, 200, body);
}

/* POST /servos with JSON like {"R1":90,"L2":45} — minimal non-JSON-lib parser.
 * Keys: logical names (R1/R2/L1/L2/R4/R3/L3/L4) OR decimal indices 0..7.
 * Values: integer degrees. */
static esp_err_t h_servos_bulk(httpd_req_t *req)
{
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
            servo_write(ch, deg);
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

static esp_err_t h_servo_center(httpd_req_t *req)
{
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) {
        servo_write(i, 90);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return send_text(req, 200, "centered all 8 servos to 90\n");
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
        { .uri="/battery",       .method=HTTP_GET,  .handler=h_battery },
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
    ESP_ERROR_CHECK(bsp_io_expander_init());
    ESP_LOGI(TAG, "I2C + CH32V003 up");

    /* Make sure the amp is OFF at boot. */
    esp_io_expander_handle_t ioe = bsp_get_io_expander_handle();
    if (ioe) esp_io_expander_set_level(ioe, IO_EXPANDER_PIN_NUM_4, 0);

    /* Servos. */
    s_pca_mutex = xSemaphoreCreateMutex();
    if (pca_init() == ESP_OK) {
        ESP_LOGI(TAG, "PCA9685 up; centering servos");
        for (int i = 0; i < SESAME_SERVO_COUNT; i++) {
            servo_write(i, 90);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    } else {
        ESP_LOGE(TAG, "PCA9685 init FAILED (continuing without servos)");
    }

    /* Mic always-on (no AFE, no wake-word; safe alongside camera). */
    s_mic_lock = xSemaphoreCreateMutex();
    s_mic_active_sem = xSemaphoreCreateBinary();
    xSemaphoreGive(s_mic_active_sem);
    if (mic_open() == ESP_OK) {
        xTaskCreatePinnedToCore(mic_reader_task, "mic", 8192, NULL, 7, NULL, 0);
    } else {
        ESP_LOGE(TAG, "mic open FAILED (continuing without audio)");
    }

    /* Camera. */
    if (init_camera() != ESP_OK) {
        ESP_LOGE(TAG, "camera init FAILED (continuing)");
    }

    /* Sonar. */
    s_sonar_lock = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(sonar_task, "sonar", 4096, NULL, 5, NULL, 1);

    /* Battery sampler. */
    xTaskCreate(battery_task, "bat", 4096, NULL, 4, NULL);

    /* Wi-Fi last so the rest is already serviceable when STA associates. */
    ESP_ERROR_CHECK(example_connect());

    start_http();

    ESP_LOGI(TAG, "sesame ready");
}
