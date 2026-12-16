/*
 * sesame-pet firmware: OV5640 MJPEG stream + ES8311 mic levels on one board.
 *
 * Camera path (legacy esp32-camera driver, JPEG-on-sensor to dodge the S3 LCD_CAM
 * YUV422 byte-slip bug): http://<ip>:81/stream (MJPEG), :80/capture, :80/af.
 * See docs/camera-build-history.md for the full bring-up story.
 *
 * Mic path (ES8311 via the waveshare BSP, 16 kHz / 2ch / 32-bit): a background
 * reader task computes per-channel peak + RMS and logs them every ~500 ms;
 * current values exposed as JSON at :80/mic.
 *
 * CONFIG_SESAME_MIC_TEST (default off) still works as a mic-only mode that skips
 * Wi-Fi and the camera — useful for USB-serial-only bench debugging.
 */
#include <string.h>
#include <math.h>
#include <sys/param.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"

#if !CONFIG_SESAME_MIC_TEST
#include "protocol_examples_common.h"
#include "esp_camera.h"
#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
#include "esp_camera_af.h"
#endif
#endif /* !CONFIG_SESAME_MIC_TEST */

static const char *TAG = "sesame";

/* ============================================================ */
/*  Mic                                                         */
/* ============================================================ */

#define MIC_SAMPLE_RATE      16000
#define MIC_CHANNELS         2
#define MIC_BITS             32
#define MIC_FRAMES_PER_READ  1024
#define MIC_BYTES_PER_FRAME  (MIC_CHANNELS * (MIC_BITS / 8))
#define MIC_READ_BYTES       (MIC_FRAMES_PER_READ * MIC_BYTES_PER_FRAME)

/* Latest measured block (24-bit effective values after >>8). Protected by
   mic_lock. Updated once per read (~64 ms); /mic reads the most recent. */
typedef struct {
    int32_t peak[MIC_CHANNELS];
    double  rms[MIC_CHANNELS];
    uint32_t seq;          /* increments every read, lets callers detect liveness */
    int64_t  updated_us;   /* esp_timer_get_time() at the end of that read */
} mic_levels_t;

static SemaphoreHandle_t mic_lock = NULL;
static mic_levels_t     mic_latest = {0};

/* Mono 16-bit ring buffer for /wav?secs=N. ~8 s @ 16 kHz = 256 KB in PSRAM. */
#define MIC_RING_SECS   8
#define MIC_RING_FRAMES (MIC_SAMPLE_RATE * MIC_RING_SECS)
static int16_t  *mic_ring = NULL;      /* MIC_RING_FRAMES int16 samples */
static uint32_t  mic_ring_write = 0;   /* next write index (mod MIC_RING_FRAMES) */
static uint64_t  mic_ring_total = 0;   /* total frames ever written */

static esp_err_t mic_open(esp_codec_dev_handle_t *out_handle)
{
    bsp_io_expander_init();          /* idempotent in practice; see note below */
    vTaskDelay(pdMS_TO_TICKS(100));

    esp_codec_dev_handle_t rec = bsp_audio_codec_microphone_init();
    if (!rec) {
        ESP_LOGE(TAG, "bsp_audio_codec_microphone_init returned NULL");
        return ESP_FAIL;
    }

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = MIC_BITS,
        .channel         = MIC_CHANNELS,
        .sample_rate     = MIC_SAMPLE_RATE,
    };
    int gain_db =
#ifdef CONFIG_SESAME_MIC_INPUT_GAIN_DB
        CONFIG_SESAME_MIC_INPUT_GAIN_DB;
#else
        30;
#endif
    esp_err_t err = esp_codec_dev_set_in_gain(rec, (float)gain_db);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "set_in_gain: 0x%x (continuing)", err);
    }
    err = esp_codec_dev_open(rec, &fs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_codec_dev_open: 0x%x", err);
        return err;
    }
    *out_handle = rec;
    ESP_LOGI(TAG, "mic opened: %d Hz / %dch / %d-bit, gain=%d dB",
             MIC_SAMPLE_RATE, MIC_CHANNELS, MIC_BITS, gain_db);
    return ESP_OK;
}

static void mic_task(void *arg)
{
    esp_codec_dev_handle_t rec = (esp_codec_dev_handle_t)arg;
    int32_t *buf = heap_caps_malloc(MIC_READ_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!buf) {
        ESP_LOGE(TAG, "failed to alloc mic buffer (%d bytes)", MIC_READ_BYTES);
        vTaskDelete(NULL);
        return;
    }

    uint32_t tick = 0;
    while (1) {
        esp_err_t err = esp_codec_dev_read(rec, buf, MIC_READ_BYTES);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_codec_dev_read: 0x%x", err);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int32_t peak[MIC_CHANNELS] = {0};
        double  sumsq[MIC_CHANNELS] = {0};
        for (int i = 0; i < MIC_FRAMES_PER_READ; i++) {
            for (int ch = 0; ch < MIC_CHANNELS; ch++) {
                /* ES8311 sends 24 bits in a 32-bit slot, LSB zeroed. */
                int32_t s = buf[i * MIC_CHANNELS + ch] >> 8;
                int32_t a = s < 0 ? -s : s;
                if (a > peak[ch]) peak[ch] = a;
                sumsq[ch] += (double)s * (double)s;
            }
        }
        double rms[MIC_CHANNELS];
        for (int ch = 0; ch < MIC_CHANNELS; ch++) {
            rms[ch] = sqrt(sumsq[ch] / MIC_FRAMES_PER_READ);
        }

        if (xSemaphoreTake(mic_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            for (int ch = 0; ch < MIC_CHANNELS; ch++) {
                mic_latest.peak[ch] = peak[ch];
                mic_latest.rms[ch]  = rms[ch];
            }
            mic_latest.seq++;
            mic_latest.updated_us = esp_timer_get_time();

            /* Append mono-downmixed 16-bit samples to the ring. Mix L+R then
               shift from 24-bit effective to 16-bit (>>8 gave 24-bit, shift
               another 9 to average+scale: (L+R)>>9 keeps headroom). */
            if (mic_ring) {
                uint32_t w = mic_ring_write;
                for (int i = 0; i < MIC_FRAMES_PER_READ; i++) {
                    int32_t L = buf[i * MIC_CHANNELS + 0] >> 8;
                    int32_t R = buf[i * MIC_CHANNELS + 1] >> 8;
                    int32_t mono = (L + R) >> 9;   /* 24b → ~15b, averaged */
                    if (mono >  32767) mono =  32767;
                    if (mono < -32768) mono = -32768;
                    mic_ring[w] = (int16_t)mono;
                    w = (w + 1) % MIC_RING_FRAMES;
                }
                mic_ring_write = w;
                mic_ring_total += MIC_FRAMES_PER_READ;
            }

            xSemaphoreGive(mic_lock);
        }

        /* Every 8th read ≈ 500 ms. */
        if ((tick++ & 0x7) == 0) {
            const double full_scale = (double)(1 << 23);
            double dbfs_rms[MIC_CHANNELS], dbfs_peak[MIC_CHANNELS];
            for (int ch = 0; ch < MIC_CHANNELS; ch++) {
                dbfs_rms[ch]  = rms[ch]  > 0 ? 20.0 * log10(rms[ch]  / full_scale) : -120.0;
                dbfs_peak[ch] = peak[ch] > 0 ? 20.0 * log10(peak[ch] / full_scale) : -120.0;
            }
            ESP_LOGI(TAG,
                "mic L: peak=%7ld (%+6.1f dBFS)  rms=%7.0f (%+6.1f dBFS) | "
                     "R: peak=%7ld (%+6.1f dBFS)  rms=%7.0f (%+6.1f dBFS)",
                (long)peak[0], dbfs_peak[0], rms[0], dbfs_rms[0],
                (long)peak[1], dbfs_peak[1], rms[1], dbfs_rms[1]);
        }
    }
}

static esp_err_t start_mic(void)
{
    mic_lock = xSemaphoreCreateMutex();
    if (!mic_lock) return ESP_ERR_NO_MEM;

    mic_ring = heap_caps_malloc(MIC_RING_FRAMES * sizeof(int16_t),
                                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!mic_ring) {
        ESP_LOGW(TAG, "mic_ring alloc failed (%u bytes); /wav disabled",
                 (unsigned)(MIC_RING_FRAMES * sizeof(int16_t)));
    } else {
        memset(mic_ring, 0, MIC_RING_FRAMES * sizeof(int16_t));
        ESP_LOGI(TAG, "mic_ring: %u frames (%d s) in PSRAM",
                 (unsigned)MIC_RING_FRAMES, MIC_RING_SECS);
    }

    esp_codec_dev_handle_t rec = NULL;
    esp_err_t err = mic_open(&rec);
    if (err != ESP_OK) return err;

    BaseType_t ok = xTaskCreatePinnedToCore(
        mic_task, "mic", 8 * 1024, rec, 5, NULL, 0);
    return ok == pdPASS ? ESP_OK : ESP_FAIL;
}

#if !CONFIG_SESAME_MIC_TEST
/* ============================================================ */
/*  Camera                                                      */
/* ============================================================ */

/* Waveshare ESP32-S3-CAM-OV5640 V1.1 DVP pin map (BSP). */
#define CAM_PIN_PWDN    -1
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK    38
#define CAM_PIN_SIOD     8      /* I2C SDA to sensor */
#define CAM_PIN_SIOC     7      /* I2C SCL to sensor */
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
        .pin_pwdn       = CAM_PIN_PWDN,
        .pin_reset      = CAM_PIN_RESET,
        .pin_xclk       = CAM_PIN_XCLK,
        .pin_sccb_sda   = CAM_PIN_SIOD,
        .pin_sccb_scl   = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7, .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5, .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3, .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1, .pin_d0 = CAM_PIN_D0,
        .pin_vsync      = CAM_PIN_VSYNC,
        .pin_href       = CAM_PIN_HREF,
        .pin_pclk       = CAM_PIN_PCLK,

        .xclk_freq_hz   = 20000000,
        .ledc_timer     = LEDC_TIMER_0,
        .ledc_channel   = LEDC_CHANNEL_0,

        .pixel_format   = PIXFORMAT_JPEG,
        .frame_size     = FRAMESIZE_SVGA,
        .jpeg_quality   = 12,
        .fb_count       = 2,
        .fb_location    = CAMERA_FB_IN_PSRAM,
        .grab_mode      = CAMERA_GRAB_LATEST,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x", err);
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "sensor PID=0x%x", s->id.PID);
        if (s->set_vflip) s->set_vflip(s, 1);
        if (s->set_hmirror) s->set_hmirror(s, 1);
    }
    return ESP_OK;
}

#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
static esp_err_t init_autofocus(void)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s || !esp_camera_af_is_supported(s)) {
        ESP_LOGW(TAG, "AF not supported for this sensor");
        return ESP_ERR_NOT_SUPPORTED;
    }
    esp_camera_af_config_t afc = {
        .mode       = ESP_CAMERA_AF_MODE_AUTO,
        .timeout_ms = 2000,
    };
    esp_err_t err = esp_camera_af_init(s, &afc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "af_init failed: 0x%x", err);
        return err;
    }
    ESP_LOGI(TAG, "AF initialised (continuous)");
    return ESP_OK;
}

static esp_err_t af_trigger_handler(httpd_req_t *req)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) { httpd_resp_send_500(req); return ESP_FAIL; }
    esp_err_t err = esp_camera_af_trigger(s);
    char body[64];
    int n = snprintf(body, sizeof(body), "{\"ok\":%s,\"err\":\"0x%x\"}\n",
                     err == ESP_OK ? "true" : "false", err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, body, n);
}

static esp_err_t af_status_handler(httpd_req_t *req)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) { httpd_resp_send_500(req); return ESP_FAIL; }
    esp_camera_af_status_t st = {0};
    esp_err_t err = esp_camera_af_get_status(s, &st);
    char body[128];
    int n = snprintf(body, sizeof(body),
                     "{\"ok\":%s,\"err\":\"0x%x\",\"raw\":%u,\"focused\":%s,\"busy\":%s}\n",
                     err == ESP_OK ? "true" : "false", err,
                     st.raw, st.focused ? "true" : "false",
                     st.busy ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, body, n);
}
#endif

static esp_err_t stream_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    char part_hdr[64];
    esp_err_t res = ESP_OK;

    while (res == ESP_OK) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGW(TAG, "fb_get failed");
            res = ESP_FAIL;
            break;
        }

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
    if (!fb) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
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
        "sesame-pet &middot; 800x600 JPEG + ES8311 mic</div>"
        "<img src='/stream' style='max-width:100%;max-height:92vh;'>"
        "</body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, page, strlen(page));
}

static esp_err_t mic_handler(httpd_req_t *req)
{
    mic_levels_t snap;
    if (xSemaphoreTake(mic_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    snap = mic_latest;
    xSemaphoreGive(mic_lock);

    const double full_scale = (double)(1 << 23);
    double dbfs_rms[MIC_CHANNELS], dbfs_peak[MIC_CHANNELS];
    for (int ch = 0; ch < MIC_CHANNELS; ch++) {
        dbfs_rms[ch]  = snap.rms[ch]  > 0 ? 20.0 * log10(snap.rms[ch]  / full_scale) : -120.0;
        dbfs_peak[ch] = snap.peak[ch] > 0 ? 20.0 * log10((double)snap.peak[ch] / full_scale) : -120.0;
    }
    int64_t age_ms = (esp_timer_get_time() - snap.updated_us) / 1000;

    char body[320];
    int n = snprintf(body, sizeof(body),
        "{\"seq\":%u,\"age_ms\":%lld,"
        "\"sample_rate\":%d,\"channels\":%d,\"bits\":%d,"
        "\"L\":{\"peak\":%ld,\"peak_dbfs\":%.1f,\"rms\":%.0f,\"rms_dbfs\":%.1f},"
        "\"R\":{\"peak\":%ld,\"peak_dbfs\":%.1f,\"rms\":%.0f,\"rms_dbfs\":%.1f}}\n",
        (unsigned)snap.seq, (long long)age_ms,
        MIC_SAMPLE_RATE, MIC_CHANNELS, MIC_BITS,
        (long)snap.peak[0], dbfs_peak[0], snap.rms[0], dbfs_rms[0],
        (long)snap.peak[1], dbfs_peak[1], snap.rms[1], dbfs_rms[1]);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, body, n);
}

/* /wav?secs=N → latest N seconds of mono 16kHz 16-bit PCM wrapped in WAV.
   N defaults to 5, clamped to [1, MIC_RING_SECS]. */
static esp_err_t wav_handler(httpd_req_t *req)
{
    if (!mic_ring) { httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ring disabled"); return ESP_FAIL; }

    int secs = 5;
    char qbuf[32];
    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen > 0 && qlen < sizeof(qbuf)) {
        if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) == ESP_OK) {
            char val[8];
            if (httpd_query_key_value(qbuf, "secs", val, sizeof(val)) == ESP_OK) {
                secs = atoi(val);
            }
        }
    }
    if (secs < 1) secs = 1;
    if (secs > MIC_RING_SECS) secs = MIC_RING_SECS;

    uint32_t n_frames = (uint32_t)secs * MIC_SAMPLE_RATE;
    uint32_t n_bytes  = n_frames * sizeof(int16_t);

    /* Snapshot the oldest-of-last-N-seconds start index under the lock,
       then copy out without holding the lock (ring data is append-only
       within a single writer, so a brief lock is enough to get a consistent
       (write, total) pair). */
    if (xSemaphoreTake(mic_lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "mic busy");
        return ESP_FAIL;
    }
    uint32_t write = mic_ring_write;
    uint64_t total = mic_ring_total;
    xSemaphoreGive(mic_lock);

    if (total < n_frames) {
        /* Not enough audio yet. */
        n_frames = (uint32_t)total;
        n_bytes  = n_frames * sizeof(int16_t);
    }

    /* Start = (write - n_frames) mod ring. */
    uint32_t start = (write + MIC_RING_FRAMES - n_frames) % MIC_RING_FRAMES;

    /* WAV header: RIFF 'WAVE' + fmt + data, PCM 16-bit mono 16kHz. */
    uint32_t sr = MIC_SAMPLE_RATE;
    uint32_t byte_rate = sr * 1 * 2;
    uint32_t data_size = n_bytes;
    uint32_t riff_size = 36 + data_size;
    uint8_t hdr[44];
    memcpy(hdr + 0, "RIFF", 4);
    hdr[4]=(uint8_t)riff_size; hdr[5]=(uint8_t)(riff_size>>8); hdr[6]=(uint8_t)(riff_size>>16); hdr[7]=(uint8_t)(riff_size>>24);
    memcpy(hdr + 8, "WAVEfmt ", 8);
    hdr[16]=16; hdr[17]=0; hdr[18]=0; hdr[19]=0;         /* fmt chunk size = 16 */
    hdr[20]=1;  hdr[21]=0;                                /* PCM */
    hdr[22]=1;  hdr[23]=0;                                /* 1 channel */
    hdr[24]=(uint8_t)sr; hdr[25]=(uint8_t)(sr>>8); hdr[26]=(uint8_t)(sr>>16); hdr[27]=(uint8_t)(sr>>24);
    hdr[28]=(uint8_t)byte_rate; hdr[29]=(uint8_t)(byte_rate>>8); hdr[30]=(uint8_t)(byte_rate>>16); hdr[31]=(uint8_t)(byte_rate>>24);
    hdr[32]=2;  hdr[33]=0;                                /* block align = 2 */
    hdr[34]=16; hdr[35]=0;                                /* bits per sample */
    memcpy(hdr + 36, "data", 4);
    hdr[40]=(uint8_t)data_size; hdr[41]=(uint8_t)(data_size>>8); hdr[42]=(uint8_t)(data_size>>16); hdr[43]=(uint8_t)(data_size>>24);

    httpd_resp_set_type(req, "audio/wav");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    char cd[64];
    snprintf(cd, sizeof(cd), "attachment; filename=\"mic-%ds.wav\"", secs);
    httpd_resp_set_hdr(req, "Content-Disposition", cd);
    if (httpd_resp_send_chunk(req, (const char *)hdr, sizeof(hdr)) != ESP_OK) return ESP_FAIL;

    /* Stream the ring in up to two slices (wrap). */
    uint32_t first = (start + n_frames <= MIC_RING_FRAMES)
                        ? n_frames
                        : (MIC_RING_FRAMES - start);
    if (first > 0) {
        if (httpd_resp_send_chunk(req, (const char *)(mic_ring + start),
                                  first * sizeof(int16_t)) != ESP_OK) return ESP_FAIL;
    }
    uint32_t rest = n_frames - first;
    if (rest > 0) {
        if (httpd_resp_send_chunk(req, (const char *)mic_ring,
                                  rest * sizeof(int16_t)) != ESP_OK) return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

static void start_http_servers(void)
{
    /* Stream on port 81 (preserves the viewer's expected endpoint). */
    httpd_config_t stream_cfg = HTTPD_DEFAULT_CONFIG();
    stream_cfg.server_port = 81;
    stream_cfg.ctrl_port   = 32769;
    stream_cfg.max_uri_handlers = 4;
    stream_cfg.stack_size  = 8192;
    httpd_handle_t stream_httpd = NULL;
    if (httpd_start(&stream_httpd, &stream_cfg) == ESP_OK) {
        httpd_uri_t stream_uri = {
            .uri = "/stream", .method = HTTP_GET,
            .handler = stream_handler, .user_ctx = NULL,
        };
        httpd_register_uri_handler(stream_httpd, &stream_uri);
        ESP_LOGI(TAG, "stream server on :81/stream");
    }

    /* Index + capture + AF + mic + wav on port 80. */
    httpd_config_t main_cfg = HTTPD_DEFAULT_CONFIG();
    main_cfg.max_uri_handlers = 10;
    httpd_handle_t main_httpd = NULL;
    if (httpd_start(&main_httpd, &main_cfg) == ESP_OK) {
        httpd_uri_t idx = {
            .uri = "/", .method = HTTP_GET,
            .handler = index_handler, .user_ctx = NULL,
        };
        httpd_uri_t cap = {
            .uri = "/capture", .method = HTTP_GET,
            .handler = capture_handler, .user_ctx = NULL,
        };
        httpd_uri_t capb = {
            .uri = "/api/capture_binary", .method = HTTP_GET,
            .handler = capture_handler, .user_ctx = NULL,
        };
        httpd_uri_t mic = {
            .uri = "/mic", .method = HTTP_GET,
            .handler = mic_handler, .user_ctx = NULL,
        };
        httpd_uri_t wav = {
            .uri = "/wav", .method = HTTP_GET,
            .handler = wav_handler, .user_ctx = NULL,
        };
        httpd_register_uri_handler(main_httpd, &idx);
        httpd_register_uri_handler(main_httpd, &cap);
        httpd_register_uri_handler(main_httpd, &capb);
        httpd_register_uri_handler(main_httpd, &mic);
        httpd_register_uri_handler(main_httpd, &wav);
#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
        httpd_uri_t af_t = {
            .uri = "/af", .method = HTTP_GET,
            .handler = af_trigger_handler, .user_ctx = NULL,
        };
        httpd_uri_t af_s = {
            .uri = "/af/status", .method = HTTP_GET,
            .handler = af_status_handler, .user_ctx = NULL,
        };
        httpd_register_uri_handler(main_httpd, &af_t);
        httpd_register_uri_handler(main_httpd, &af_s);
        ESP_LOGI(TAG, "main server on :80 (/, /capture, /api/capture_binary, /mic, /wav, /af, /af/status)");
#else
        ESP_LOGI(TAG, "main server on :80 (/, /capture, /api/capture_binary, /mic, /wav)");
#endif
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(example_connect());

    /* Bring the mic up before the camera: both talk to the CH32V003 IO
       expander and share the sensor I2C bus; the BSP handles bus init on
       the mic path, and the camera's SCCB probe then re-uses the already-
       live bus. Doing it the other way round works too but produces a
       noisier log. */
    if (start_mic() != ESP_OK) {
        ESP_LOGE(TAG, "mic start failed (continuing without audio)");
    }

    if (init_camera() != ESP_OK) {
        ESP_LOGE(TAG, "camera init failed, halting");
        return;
    }
#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
    (void)init_autofocus();
#endif
    start_http_servers();
    ESP_LOGI(TAG, "ready — camera :81/stream, mic :80/mic");
}
#endif /* !CONFIG_SESAME_MIC_TEST */

#if CONFIG_SESAME_MIC_TEST
/* Mic-only mode: no Wi-Fi, no camera. Levels printed over USB-serial-JTAG. */
void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_LOGI(TAG, "SESAME mic-sanity mode (no Wi-Fi, no camera)");
    if (start_mic() != ESP_OK) {
        ESP_LOGE(TAG, "mic start failed, halting");
        return;
    }
    ESP_LOGI(TAG, "mic-sanity ready; clap near the board to see the levels move");
}
#endif /* CONFIG_SESAME_MIC_TEST */
