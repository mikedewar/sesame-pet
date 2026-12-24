/*
 * sensor-fw: minimal firmware for the sesame-pet sensor website.
 *
 * Exposes everything the Pi dashboard needs over one HTTP host:
 *   :81/stream          multipart MJPEG, 800x600
 *   :80/capture         single JPEG
 *   :80/                tiny viewer
 *   :80/mic             {L:{peak,peak_dbfs,rms,rms_dbfs}, R:{...}}
 *   :80/wav?ch=L|R&secs=N  WAV of the last N s of raw (pre-AFE) mic ch
 *                          secs 1..RING_SECS (default 1)
 *                          ch=M (default) returns the mono sum
 *   :80/sonar           {seq, samples:[{t_ms, mm}, ...]} last ~5 s
 *
 * No wake-word, no AFE, no SRP-PHAT, no utterance capture. This is a sensor
 * tap, not the pet brain.
 */

#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>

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
#include "nvs_flash.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"

#include "protocol_examples_common.h"

static const char *TAG = "sensor";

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

#define PART_BOUNDARY "123456789000000000000987654321"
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
        /* -1 so esp32-camera reuses BSP's live I2C bus; see memory
           esp32-camera-sccb-pins-trap. */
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
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x", err);
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "sensor PID=0x%x", s->id.PID);
        if (s->set_vflip)   s->set_vflip(s, 1);
        if (s->set_hmirror) s->set_hmirror(s, 1);
    }
    return ESP_OK;
}

/* ============================================================ */
/*  Mic: stereo ring (pre-AFE, pre-mono-fold)                   */
/* ============================================================ */

#define MIC_SAMPLE_RATE   16000
#define MIC_CHANNELS      2
#define MIC_BITS          32
#define MIC_GAIN_DB       42
#define MIC_FRAMES_PER_READ 256
#define MIC_RING_SECS     3                       /* 3 s stereo @ 16 kHz, int16 = 192 KB */
#define MIC_RING_FRAMES   (MIC_SAMPLE_RATE * MIC_RING_SECS)

static esp_codec_dev_handle_t s_rec = NULL;
static SemaphoreHandle_t      s_mic_lock = NULL;

/* mic_ring holds int16 stereo-interleaved samples: [L0, R0, L1, R1, ...] */
static int16_t  *s_mic_ring = NULL;
static uint32_t  s_mic_write = 0;    /* next stereo-frame index, mod MIC_RING_FRAMES */
static uint64_t  s_mic_total = 0;    /* total stereo frames ever written */

/* Latest per-channel peak/rms updated at the same cadence as the reader. */
static int32_t s_peak_24[2] = {0, 0};
static double  s_rms_24[2]  = {0, 0};
static uint32_t s_mic_seq  = 0;
static int64_t  s_mic_updated_us = 0;

static esp_err_t start_mic(void)
{
    s_mic_lock = xSemaphoreCreateMutex();
    if (!s_mic_lock) return ESP_FAIL;

    ESP_ERROR_CHECK(bsp_io_expander_init());
    vTaskDelay(pdMS_TO_TICKS(100));

    s_rec = bsp_audio_codec_microphone_init();
    if (!s_rec) {
        ESP_LOGE(TAG, "bsp_audio_codec_microphone_init returned NULL");
        return ESP_FAIL;
    }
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
    if (!s_mic_ring) {
        ESP_LOGE(TAG, "mic ring alloc %u failed", (unsigned)ring_bytes);
        return ESP_ERR_NO_MEM;
    }
    memset(s_mic_ring, 0, ring_bytes);
    ESP_LOGI(TAG, "mic ring: %d frames stereo int16 (%u B PSRAM)",
             MIC_RING_FRAMES, (unsigned)ring_bytes);
    return ESP_OK;
}

static void mic_reader_task(void *arg)
{
    const size_t dma_bytes = (size_t)MIC_FRAMES_PER_READ * sizeof(int32_t) * MIC_CHANNELS;
    int32_t *dma = heap_caps_malloc(dma_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!dma) {
        ESP_LOGE(TAG, "mic dma alloc %u failed", (unsigned)dma_bytes);
        vTaskDelete(NULL);
        return;
    }

    /* Report interval ~500 ms: 500ms / (256/16000 s) ≈ 31 reads. */
    const int reports_per = (MIC_SAMPLE_RATE / MIC_FRAMES_PER_READ) / 2;
    int acc = 0;
    double sumsq[2] = {0, 0};
    int32_t peak[2] = {0, 0};
    uint64_t accum_frames = 0;

    while (1) {
        esp_err_t err = esp_codec_dev_read(s_rec, dma, dma_bytes);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "codec_read 0x%x", err);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        /* Convert 32-bit stereo (24-bit effective in high byte) → int16.
           Codec stores sign-extended 24-bit in top of the int32; >>16 gives
           int16 with the top 8 bits of the 24-bit sample. Keep track of
           the ORIGINAL 24-bit magnitude for dBFS math. */
        if (xSemaphoreTake(s_mic_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            uint32_t w = s_mic_write;
            for (int i = 0; i < MIC_FRAMES_PER_READ; i++) {
                int32_t L32 = dma[i * 2 + 0];
                int32_t R32 = dma[i * 2 + 1];
                int16_t L16 = (int16_t)(L32 >> 16);
                int16_t R16 = (int16_t)(R32 >> 16);
                s_mic_ring[w * 2 + 0] = L16;
                s_mic_ring[w * 2 + 1] = R16;
                w = (w + 1) % MIC_RING_FRAMES;

                /* Peak/RMS on the original 24-bit (shift >>8). */
                int32_t L24 = L32 >> 8;
                int32_t R24 = R32 >> 8;
                int32_t aL = L24 < 0 ? -L24 : L24;
                int32_t aR = R24 < 0 ? -R24 : R24;
                if (aL > peak[0]) peak[0] = aL;
                if (aR > peak[1]) peak[1] = aR;
                sumsq[0] += (double)L24 * (double)L24;
                sumsq[1] += (double)R24 * (double)R24;
            }
            s_mic_write = w;
            s_mic_total += MIC_FRAMES_PER_READ;
            accum_frames += MIC_FRAMES_PER_READ;
            xSemaphoreGive(s_mic_lock);
        }

        if (++acc >= reports_per) {
            double rms[2] = {
                accum_frames > 0 ? sqrt(sumsq[0] / (double)accum_frames) : 0.0,
                accum_frames > 0 ? sqrt(sumsq[1] / (double)accum_frames) : 0.0,
            };
            if (xSemaphoreTake(s_mic_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
                s_peak_24[0] = peak[0];
                s_peak_24[1] = peak[1];
                s_rms_24[0]  = rms[0];
                s_rms_24[1]  = rms[1];
                s_mic_seq++;
                s_mic_updated_us = esp_timer_get_time();
                xSemaphoreGive(s_mic_lock);
            }
            acc = 0;
            sumsq[0] = sumsq[1] = 0;
            peak[0] = peak[1] = 0;
            accum_frames = 0;
        }
    }
}

/* ============================================================ */
/*  Sonar: US-100 on UART1                                      */
/* ============================================================ */

#define SONAR_UART        UART_NUM_1
#define SONAR_PIN_TX      GPIO_NUM_43
#define SONAR_PIN_RX      GPIO_NUM_44
#define SONAR_BAUD        9600
#define SONAR_PERIOD_MS   100          /* 10 Hz */
#define SONAR_TIMEOUT_MS  150
#define SONAR_MAX_MM      4500

#define SONAR_RING_LEN    64           /* ~6.4 s @ 10 Hz */

typedef struct {
    int64_t t_ms;   /* wall-clock ms since boot */
    int16_t mm;     /* -1 for TIMEOUT, -2 for SHORT, -3 for DRIVER_ERR */
} sonar_sample_t;

static sonar_sample_t s_sonar_ring[SONAR_RING_LEN];
static uint32_t       s_sonar_write = 0;
static uint64_t       s_sonar_total = 0;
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
    ESP_LOGI(TAG, "sonar UART1 ready: TX=GPIO%d RX=GPIO%d @ %d baud",
             SONAR_PIN_TX, SONAR_PIN_RX, SONAR_BAUD);

    while (1) {
        int mm = sonar_read_mm();
        int64_t t_ms = esp_timer_get_time() / 1000;
        if (xSemaphoreTake(s_sonar_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            s_sonar_ring[s_sonar_write].t_ms = t_ms;
            s_sonar_ring[s_sonar_write].mm   = (int16_t)mm;
            s_sonar_write = (s_sonar_write + 1) % SONAR_RING_LEN;
            s_sonar_total++;
            xSemaphoreGive(s_sonar_lock);
        }
        vTaskDelay(pdMS_TO_TICKS(SONAR_PERIOD_MS));
    }
}

/* ============================================================ */
/*  HTTP handlers                                               */
/* ============================================================ */

static esp_err_t stream_handler(httpd_req_t *req)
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
            int hlen = snprintf(part_hdr, sizeof(part_hdr), STREAM_PART,
                                (unsigned)fb->len);
            res = httpd_resp_send_chunk(req, part_hdr, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        }
        esp_camera_fb_return(fb);
    }
    return res;
}

static esp_err_t capture_handler(httpd_req_t *req)
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { httpd_resp_send_500(req); return ESP_FAIL; }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    return res;
}

static esp_err_t index_handler(httpd_req_t *req)
{
    const char *page =
        "<!doctype html><html><body style='margin:0;background:#111;color:#eee;"
        "font-family:sans-serif;text-align:center'>"
        "<div style='padding:6px;font-size:12px;opacity:.7'>"
        "sensor-fw &middot; /stream /capture /mic /wav?ch=L|R|M&secs=N /sonar"
        "</div>"
        "<img src='/stream' style='max-width:100%;max-height:92vh;'>"
        "</body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, page, strlen(page));
}

static esp_err_t mic_handler(httpd_req_t *req)
{
    int32_t peak[2]; double rms[2]; uint32_t seq; int64_t age_ms;
    if (xSemaphoreTake(s_mic_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        httpd_resp_send_500(req); return ESP_FAIL;
    }
    peak[0] = s_peak_24[0]; peak[1] = s_peak_24[1];
    rms[0]  = s_rms_24[0];  rms[1]  = s_rms_24[1];
    seq     = s_mic_seq;
    age_ms  = (esp_timer_get_time() - s_mic_updated_us) / 1000;
    xSemaphoreGive(s_mic_lock);

    const double fs = (double)(1 << 23);
    double pdB[2], rdB[2];
    for (int ch = 0; ch < 2; ch++) {
        pdB[ch] = peak[ch] > 0 ? 20.0 * log10((double)peak[ch] / fs) : -120.0;
        rdB[ch] = rms[ch]  > 0 ? 20.0 * log10(rms[ch] / fs)         : -120.0;
    }

    char body[320];
    int n = snprintf(body, sizeof(body),
        "{\"seq\":%u,\"age_ms\":%lld,"
        "\"sample_rate\":%d,\"channels\":%d,\"bits\":%d,"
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

/* /wav?ch=L|R|M&secs=N — returns WAV of the latest N seconds of the selected
   channel. Mono 16kHz int16. ch=M (default) = (L+R)/2. */
static esp_err_t wav_handler(httpd_req_t *req)
{
    if (!s_mic_ring) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no ring");
        return ESP_FAIL;
    }

    char ch = 'M';
    int secs = 1;
    char qbuf[32], val[8];
    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen > 0 && qlen < sizeof(qbuf)) {
        if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) == ESP_OK) {
            if (httpd_query_key_value(qbuf, "ch", val, sizeof(val)) == ESP_OK) {
                if (val[0] == 'L' || val[0] == 'l') ch = 'L';
                else if (val[0] == 'R' || val[0] == 'r') ch = 'R';
                else ch = 'M';
            }
            if (httpd_query_key_value(qbuf, "secs", val, sizeof(val)) == ESP_OK) {
                secs = atoi(val);
            }
        }
    }
    if (secs < 1) secs = 1;
    if (secs > MIC_RING_SECS) secs = MIC_RING_SECS;
    uint32_t n_frames = (uint32_t)secs * MIC_SAMPLE_RATE;

    /* Snapshot read window. */
    if (xSemaphoreTake(s_mic_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "mic busy");
        return ESP_FAIL;
    }
    uint32_t write = s_mic_write;
    uint64_t total = s_mic_total;
    xSemaphoreGive(s_mic_lock);

    if ((uint64_t)n_frames > total) n_frames = (uint32_t)total;
    uint32_t start = (write + MIC_RING_FRAMES - n_frames) % MIC_RING_FRAMES;

    uint32_t data_bytes = n_frames * sizeof(int16_t);  /* mono output */

    uint8_t hdr[44];
    memset(hdr, 0, sizeof(hdr));
    uint32_t total_sz = data_bytes + 36;
    memcpy(hdr, "RIFF", 4);
    hdr[4]=(uint8_t)total_sz; hdr[5]=(uint8_t)(total_sz>>8);
    hdr[6]=(uint8_t)(total_sz>>16); hdr[7]=(uint8_t)(total_sz>>24);
    memcpy(hdr + 8, "WAVEfmt ", 8);
    hdr[16]=16;                                /* fmt chunk size */
    hdr[20]=1;                                 /* PCM */
    hdr[22]=1;                                 /* 1 channel out */
    uint32_t sr = MIC_SAMPLE_RATE;
    hdr[24]=(uint8_t)sr; hdr[25]=(uint8_t)(sr>>8);
    hdr[26]=(uint8_t)(sr>>16); hdr[27]=(uint8_t)(sr>>24);
    uint32_t byterate = sr * 2;
    hdr[28]=(uint8_t)byterate; hdr[29]=(uint8_t)(byterate>>8);
    hdr[30]=(uint8_t)(byterate>>16); hdr[31]=(uint8_t)(byterate>>24);
    hdr[32]=2; hdr[33]=0;                       /* block align */
    hdr[34]=16; hdr[35]=0;                      /* bits per sample */
    memcpy(hdr + 36, "data", 4);
    hdr[40]=(uint8_t)data_bytes; hdr[41]=(uint8_t)(data_bytes>>8);
    hdr[42]=(uint8_t)(data_bytes>>16); hdr[43]=(uint8_t)(data_bytes>>24);

    httpd_resp_set_type(req, "audio/wav");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    char cd[64];
    snprintf(cd, sizeof(cd), "attachment; filename=\"mic-%c-%ds.wav\"", ch, secs);
    httpd_resp_set_hdr(req, "Content-Disposition", cd);
    if (httpd_resp_send_chunk(req, (const char *)hdr, sizeof(hdr)) != ESP_OK) return ESP_FAIL;

    /* Emit mono samples in chunks. We copy a small buffer each pass so we
       never hold the mic lock while sending. */
    const uint32_t CHUNK_FRAMES = 1024;
    int16_t out[1024];
    uint32_t sent = 0;
    while (sent < n_frames) {
        uint32_t take = n_frames - sent;
        if (take > CHUNK_FRAMES) take = CHUNK_FRAMES;

        for (uint32_t i = 0; i < take; i++) {
            uint32_t idx = (start + sent + i) % MIC_RING_FRAMES;
            int16_t L = s_mic_ring[idx * 2 + 0];
            int16_t R = s_mic_ring[idx * 2 + 1];
            int32_t v;
            if (ch == 'L')      v = L;
            else if (ch == 'R') v = R;
            else                v = ((int32_t)L + (int32_t)R) / 2;
            if (v > INT16_MAX) v = INT16_MAX;
            if (v < INT16_MIN) v = INT16_MIN;
            out[i] = (int16_t)v;
        }
        if (httpd_resp_send_chunk(req, (const char *)out,
                                  take * sizeof(int16_t)) != ESP_OK) {
            return ESP_FAIL;
        }
        sent += take;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

/* /sonar — JSON of the last ~6 s of samples. */
static esp_err_t sonar_handler(httpd_req_t *req)
{
    /* Snapshot. */
    sonar_sample_t snap[SONAR_RING_LEN];
    uint32_t count;
    if (xSemaphoreTake(s_sonar_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        httpd_resp_send_500(req); return ESP_FAIL;
    }
    count = (s_sonar_total < SONAR_RING_LEN) ? (uint32_t)s_sonar_total : SONAR_RING_LEN;
    uint32_t start = (s_sonar_total < SONAR_RING_LEN)
                        ? 0
                        : s_sonar_write;
    for (uint32_t i = 0; i < count; i++) {
        snap[i] = s_sonar_ring[(start + i) % SONAR_RING_LEN];
    }
    uint64_t total = s_sonar_total;
    xSemaphoreGive(s_sonar_lock);

    /* Build JSON into a chunk-sized buffer and stream it. */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    char buf[128];
    int n = snprintf(buf, sizeof(buf),
                     "{\"seq\":%llu,\"max_mm\":%d,\"samples\":[",
                     (unsigned long long)total, SONAR_MAX_MM);
    if (httpd_resp_send_chunk(req, buf, n) != ESP_OK) return ESP_FAIL;

    for (uint32_t i = 0; i < count; i++) {
        n = snprintf(buf, sizeof(buf),
                     "%s{\"t_ms\":%lld,\"mm\":%d}",
                     i == 0 ? "" : ",",
                     (long long)snap[i].t_ms, (int)snap[i].mm);
        if (httpd_resp_send_chunk(req, buf, n) != ESP_OK) return ESP_FAIL;
    }
    const char *tail = "]}\n";
    if (httpd_resp_send_chunk(req, tail, strlen(tail)) != ESP_OK) return ESP_FAIL;
    return httpd_resp_send_chunk(req, NULL, 0);
}

/* ============================================================ */
/*  HTTP servers                                                */
/* ============================================================ */

static void start_http_servers(void)
{
    /* Stream on :81 (clients expect it there; same convention as main fw). */
    httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
    scfg.server_port = 81;
    scfg.ctrl_port   = 32769;
    scfg.max_uri_handlers = 4;
    scfg.stack_size  = 8192;
    httpd_handle_t sh = NULL;
    if (httpd_start(&sh, &scfg) == ESP_OK) {
        httpd_uri_t u = { .uri = "/stream", .method = HTTP_GET,
                          .handler = stream_handler, .user_ctx = NULL };
        httpd_register_uri_handler(sh, &u);
        ESP_LOGI(TAG, "stream server on :81/stream");
    }

    /* Rest on :80. */
    httpd_config_t mcfg = HTTPD_DEFAULT_CONFIG();
    mcfg.max_uri_handlers = 12;
    mcfg.stack_size  = 8192;
    httpd_handle_t mh = NULL;
    if (httpd_start(&mh, &mcfg) == ESP_OK) {
        httpd_uri_t idx   = { .uri = "/",        .method = HTTP_GET, .handler = index_handler,   .user_ctx = NULL };
        httpd_uri_t cap   = { .uri = "/capture", .method = HTTP_GET, .handler = capture_handler, .user_ctx = NULL };
        httpd_uri_t mic   = { .uri = "/mic",     .method = HTTP_GET, .handler = mic_handler,     .user_ctx = NULL };
        httpd_uri_t wav   = { .uri = "/wav",     .method = HTTP_GET, .handler = wav_handler,     .user_ctx = NULL };
        httpd_uri_t son   = { .uri = "/sonar",   .method = HTTP_GET, .handler = sonar_handler,   .user_ctx = NULL };
        httpd_register_uri_handler(mh, &idx);
        httpd_register_uri_handler(mh, &cap);
        httpd_register_uri_handler(mh, &mic);
        httpd_register_uri_handler(mh, &wav);
        httpd_register_uri_handler(mh, &son);
        ESP_LOGI(TAG, "main server on :80 (/, /capture, /mic, /wav, /sonar)");
    }
}

/* ============================================================ */
/*  Main                                                        */
/* ============================================================ */

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(example_connect());

    s_sonar_lock = xSemaphoreCreateMutex();

    /* Mic first (BSP convention; matches main/isolation ordering). */
    if (start_mic() != ESP_OK) {
        ESP_LOGE(TAG, "mic start failed (continuing without audio)");
    } else {
        xTaskCreatePinnedToCore(mic_reader_task, "mic", 8192, NULL, 7, NULL, 0);
    }

    if (init_camera() != ESP_OK) {
        ESP_LOGE(TAG, "camera init failed, halting");
        return;
    }

    xTaskCreatePinnedToCore(sonar_task, "sonar", 4096, NULL, 5, NULL, 1);

    start_http_servers();
    ESP_LOGI(TAG, "ready — :81/stream, :80/mic, :80/wav, :80/sonar");
}
