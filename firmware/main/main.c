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
#include <stdarg.h>
#include <stdio.h>
#include <sys/param.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#if CONFIG_SESAME_DIAG_ENABLE
#include "diag.h"
#include "diag_cmds.h"
#endif

#include "wake_beep.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"

#include "esp_wn_iface.h"
#include "esp_wn_models.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "esp_afe_doa.h"
#include "model_path.h"
#include "esp_process_sdkconfig.h"
#include "esp_task_wdt.h"

#include "esp_http_client.h"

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

/* Stereo 16-bit ring for DOA. Holds the most recent DOA_RING_FRAMES of
   interleaved [L,R,L,R…] int16 samples (fed from feed_task before the RMNM
   collapse).  SRP-PHAT needs a chunk of recent speech, not a continuous feed,
   so detect_task reads DOA_WIN_FRAMES samples out on each wakeword hit.
   Mics are 32 mm apart (Waveshare board dims); d_mics=0.032 m, horizontal L/R
   axis.  Front/back ambiguity is unresolvable with 2 collinear mics. */
#define DOA_WIN_FRAMES   1024                      /* esp_afe_doa frame size */
#define DOA_RING_FRAMES  (MIC_SAMPLE_RATE)         /* 1 s stereo ≈ 64 KB */
#define DOA_MIC_SPACING  0.032f                    /* metres */
static int16_t  *doa_ring = NULL;                  /* interleaved L,R */
static uint32_t  doa_ring_write = 0;               /* stereo-frame index, mod DOA_RING_FRAMES */
static int16_t  *doa_scratch = NULL;               /* DOA_WIN_FRAMES * 2 int16 */
static afe_doa_handle_t *s_doa = NULL;
static volatile float s_last_doa_deg = -1.0f;      /* most recent angle; -1 = never */

/* Snapshot the most recent DOA_WIN_FRAMES stereo frames into doa_scratch,
   oldest-first interleaved [L,R,…]. Must be called with mic_lock held so
   doa_ring_write can't race us. */
static void doa_snapshot_recent(void)
{
    if (!doa_ring || !doa_scratch) return;
    uint32_t w     = doa_ring_write;                           /* exclusive end */
    uint32_t start = (w + DOA_RING_FRAMES - DOA_WIN_FRAMES) % DOA_RING_FRAMES;
    /* Possibly wraps once. */
    uint32_t first = DOA_RING_FRAMES - start;
    if (first >= DOA_WIN_FRAMES) {
        memcpy(doa_scratch, &doa_ring[start * 2],
               DOA_WIN_FRAMES * 2 * sizeof(int16_t));
    } else {
        memcpy(doa_scratch, &doa_ring[start * 2],
               first * 2 * sizeof(int16_t));
        memcpy(&doa_scratch[first * 2], &doa_ring[0],
               (DOA_WIN_FRAMES - first) * 2 * sizeof(int16_t));
    }
}

/* ES8311 I2S feeds 2 real mics + 2 null channels at 32-bit / 2ch / 16 kHz.
   AFE wants a "reference-mic-null-mic" (RMNM) input, which the feed task
   rearranges in-place: [R M N M] from [M M]. */
#define AFE_RAW_CHANNELS    4
#define AFE_INPUT_FORMAT    "RMNM"

static esp_codec_dev_handle_t s_rec = NULL;
static esp_afe_sr_iface_t    *s_afe_handle = NULL;
static esp_afe_sr_data_t     *s_afe_data   = NULL;
static volatile int           s_speech_run = 0;
static volatile int           s_wakeword_hit = 0;   /* bumped on each WAKENET_DETECTED */

static esp_err_t codec_open(void)
{
    bsp_io_expander_init();          /* idempotent in practice */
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
    /* esp-sr reference designs use the ES8311's full 42 dB PGA for wake-word;
       30 dB left peaks ~-37 dBFS and WakeNet didn't fire reliably.
       Kconfig override still wins in mic-sanity mode. */
    int gain_db =
#ifdef CONFIG_SESAME_MIC_INPUT_GAIN_DB
        CONFIG_SESAME_MIC_INPUT_GAIN_DB;
#else
        42;
#endif
    esp_err_t err = esp_codec_dev_set_in_gain(s_rec, (float)gain_db);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "set_in_gain: 0x%x (continuing)", err);
    }
    err = esp_codec_dev_open(s_rec, &fs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_codec_dev_open: 0x%x", err);
        return err;
    }
    ESP_LOGI(TAG, "codec opened: %d Hz / %dch / %d-bit, gain=%d dB",
             MIC_SAMPLE_RATE, MIC_CHANNELS, MIC_BITS, gain_db);
    return ESP_OK;
}

static void feed_task(void *arg)
{
    esp_afe_sr_data_t *afe_data = (esp_afe_sr_data_t *)arg;
    int audio_chunksize = s_afe_handle->get_feed_chunksize(afe_data);
    int nch             = s_afe_handle->get_feed_channel_num(afe_data);
    (void)nch;       /* configured via AFE_INPUT_FORMAT; must match AFE_RAW_CHANNELS */

    const size_t raw_bytes = (size_t)audio_chunksize * sizeof(int16_t) * AFE_RAW_CHANNELS;
    int16_t *i2s_buf = heap_caps_malloc(raw_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!i2s_buf) {
        ESP_LOGE(TAG, "feed_task: alloc %u failed", (unsigned)raw_bytes);
        vTaskDelete(NULL);
        return;
    }

    /* We read 32-bit stereo from the codec, so a separate 32-bit DMA buffer
       sized to produce `audio_chunksize` stereo frames.  Then downshift to
       int16 and expand to RMNM in i2s_buf. */
    const size_t dma_bytes = (size_t)audio_chunksize * sizeof(int32_t) * MIC_CHANNELS;
    int32_t *dma_buf = heap_caps_malloc(dma_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!dma_buf) {
        ESP_LOGE(TAG, "feed_task: dma alloc %u failed", (unsigned)dma_bytes);
        free(i2s_buf);
        vTaskDelete(NULL);
        return;
    }

    esp_task_wdt_add(NULL);
    while (s_speech_run) {
        esp_err_t err = esp_codec_dev_read(s_rec, dma_buf, dma_bytes);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "feed_task: codec_read 0x%x", err);
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        /* Convert 32-bit stereo → 16-bit RMNM.
           Codec puts 24 effective bits in the high slot, so >>16 shifts to
           ~int16.  R is zero (no echo-cancel reference); N is zero.
           We also keep a raw L/R copy going into doa_ring for post-wake DOA. */
        for (int i = 0; i < audio_chunksize; i++) {
            int16_t L = (int16_t)(dma_buf[i * 2 + 0] >> 16);
            int16_t R = (int16_t)(dma_buf[i * 2 + 1] >> 16);
            i2s_buf[i * 4 + 0] = 0;    /* Reference (none) */
            i2s_buf[i * 4 + 1] = L;    /* Mic 1 */
            i2s_buf[i * 4 + 2] = 0;    /* Null */
            i2s_buf[i * 4 + 3] = R;    /* Mic 2 */
        }

        if (doa_ring) {
            uint32_t w = doa_ring_write;
            for (int i = 0; i < audio_chunksize; i++) {
                doa_ring[w * 2 + 0] = (int16_t)(dma_buf[i * 2 + 0] >> 16);
                doa_ring[w * 2 + 1] = (int16_t)(dma_buf[i * 2 + 1] >> 16);
                w = (w + 1) % DOA_RING_FRAMES;
            }
            doa_ring_write = w;
        }

        s_afe_handle->feed(afe_data, i2s_buf);
        esp_task_wdt_reset();
    }

    free(i2s_buf);
    free(dma_buf);
    esp_task_wdt_delete(NULL);
    vTaskDelete(NULL);
}

/* ============================================================ */
/*  Utterance capture → POST to whisper-serve                   */
/* ============================================================ */

#ifndef CONFIG_SESAME_WHISPER_SERVE_URL
#define CONFIG_SESAME_WHISPER_SERVE_URL "http://pi-diane:8780/transcribe"
#endif
#ifndef CONFIG_SESAME_UTTERANCE_MAX_SECS
#define CONFIG_SESAME_UTTERANCE_MAX_SECS 5
#endif
#ifndef CONFIG_SESAME_UTTERANCE_SILENCE_MS
#define CONFIG_SESAME_UTTERANCE_SILENCE_MS 800
#endif

#define UTT_MAX_FRAMES  (MIC_SAMPLE_RATE * CONFIG_SESAME_UTTERANCE_MAX_SECS)
#define UTT_WAV_HDR     44
#define UTT_WAV_BYTES   (UTT_WAV_HDR + UTT_MAX_FRAMES * (int)sizeof(int16_t))

/* Capture state. detect_task owns writes; a one-shot post_task consumes once. */
typedef enum {
    UTT_IDLE = 0,
    UTT_RECORDING,
    UTT_POSTING,
} utt_state_t;

static volatile utt_state_t s_utt_state = UTT_IDLE;
static int16_t  *s_utt_buf = NULL;        /* PSRAM; reused across utterances */
static uint32_t  s_utt_write = 0;         /* samples written so far */
static uint32_t  s_utt_silence_frames = 0;/* consecutive VAD-silent samples */

static void wav_fill_header(uint8_t *hdr, uint32_t pcm_bytes, uint32_t sample_rate)
{
    uint32_t riff_size = 36 + pcm_bytes;
    memcpy(hdr + 0,  "RIFF", 4);
    hdr[4] = riff_size & 0xff;
    hdr[5] = (riff_size >> 8) & 0xff;
    hdr[6] = (riff_size >> 16) & 0xff;
    hdr[7] = (riff_size >> 24) & 0xff;
    memcpy(hdr + 8,  "WAVE", 4);
    memcpy(hdr + 12, "fmt ", 4);
    hdr[16] = 16; hdr[17] = 0; hdr[18] = 0; hdr[19] = 0;   /* fmt size */
    hdr[20] = 1;  hdr[21] = 0;                             /* PCM */
    hdr[22] = 1;  hdr[23] = 0;                             /* mono */
    hdr[24] = sample_rate & 0xff;
    hdr[25] = (sample_rate >> 8) & 0xff;
    hdr[26] = (sample_rate >> 16) & 0xff;
    hdr[27] = (sample_rate >> 24) & 0xff;
    uint32_t byte_rate = sample_rate * 2;
    hdr[28] = byte_rate & 0xff;
    hdr[29] = (byte_rate >> 8) & 0xff;
    hdr[30] = (byte_rate >> 16) & 0xff;
    hdr[31] = (byte_rate >> 24) & 0xff;
    hdr[32] = 2; hdr[33] = 0;                              /* block align */
    hdr[34] = 16; hdr[35] = 0;                             /* bits/sample */
    memcpy(hdr + 36, "data", 4);
    hdr[40] = pcm_bytes & 0xff;
    hdr[41] = (pcm_bytes >> 8) & 0xff;
    hdr[42] = (pcm_bytes >> 16) & 0xff;
    hdr[43] = (pcm_bytes >> 24) & 0xff;
}

/* Runs on a short-lived task so we don't block AFE while whisper churns on
   the Pi (~7s on base.en).  `arg` is the sample count (as uintptr_t) to pull
   out of s_utt_buf. */
static void post_task(void *arg)
{
    uint32_t n_frames = (uint32_t)(uintptr_t)arg;
    if (!s_utt_buf || n_frames == 0) {
        ESP_LOGW(TAG, "post_task: nothing to send");
        s_utt_state = UTT_IDLE;
        vTaskDelete(NULL);
        return;
    }

    uint32_t pcm_bytes = n_frames * (uint32_t)sizeof(int16_t);
    uint32_t total     = UTT_WAV_HDR + pcm_bytes;
    uint8_t  hdr[UTT_WAV_HDR];
    wav_fill_header(hdr, pcm_bytes, MIC_SAMPLE_RATE);

    esp_http_client_config_t cfg = {
        .url               = CONFIG_SESAME_WHISPER_SERVE_URL,
        .method            = HTTP_METHOD_POST,
        .timeout_ms        = 30000,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        ESP_LOGE(TAG, "http_client_init failed");
        s_utt_state = UTT_IDLE;
        vTaskDelete(NULL);
        return;
    }
    esp_http_client_set_header(client, "Content-Type", "audio/wav");

    int64_t t0 = esp_timer_get_time();
    esp_err_t err = esp_http_client_open(client, total);
    if (err == ESP_OK) {
        esp_http_client_write(client, (const char *)hdr, UTT_WAV_HDR);
        esp_http_client_write(client, (const char *)s_utt_buf, pcm_bytes);
        int64_t clen = esp_http_client_fetch_headers(client);
        int status = esp_http_client_get_status_code(client);
        char body[512] = {0};
        int rd = esp_http_client_read_response(client, body, sizeof(body) - 1);
        if (rd < 0) rd = 0;
        body[rd] = 0;
        int64_t elapsed_ms = (esp_timer_get_time() - t0) / 1000;
        ESP_LOGI(TAG,
            "whisper POST: %u bytes, status=%d, %lld ms, clen=%lld",
            (unsigned)total, status, elapsed_ms, (long long)clen);
        ESP_LOGI(TAG, "whisper reply: %s", body);
    } else {
        ESP_LOGE(TAG, "http_client_open: %s", esp_err_to_name(err));
    }

    esp_http_client_close(client);
    esp_http_client_cleanup(client);
    s_utt_state = UTT_IDLE;
    vTaskDelete(NULL);
}

static void detect_task(void *arg)
{
    esp_afe_sr_data_t *afe_data = (esp_afe_sr_data_t *)arg;
    uint32_t tick = 0;
    const uint32_t silence_target = (uint32_t)MIC_SAMPLE_RATE *
                                    (uint32_t)CONFIG_SESAME_UTTERANCE_SILENCE_MS / 1000;

    /* One-time utterance buffer in PSRAM; survives the lifetime of the task. */
    s_utt_buf = heap_caps_malloc(UTT_MAX_FRAMES * sizeof(int16_t),
                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_utt_buf) {
        ESP_LOGW(TAG, "utterance buffer alloc failed (%u bytes); POST disabled",
                 (unsigned)(UTT_MAX_FRAMES * sizeof(int16_t)));
    } else {
        ESP_LOGI(TAG, "utterance buffer: %u frames (%d s) in PSRAM",
                 (unsigned)UTT_MAX_FRAMES, CONFIG_SESAME_UTTERANCE_MAX_SECS);
    }

    esp_task_wdt_add(NULL);

    while (s_speech_run) {
        afe_fetch_result_t *res = s_afe_handle->fetch(afe_data);
        if (!res || res->ret_value == ESP_FAIL) {
            ESP_LOGW(TAG, "afe fetch error");
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* res->data is cleaned mono int16 @ 16 kHz, length res->data_size bytes. */
        int n = res->data_size / (int)sizeof(int16_t);
        int16_t *s = res->data;

        int32_t peak_v = 0;
        double  sumsq = 0;
        for (int i = 0; i < n; i++) {
            int32_t a = s[i] < 0 ? -s[i] : s[i];
            if (a > peak_v) peak_v = a;
            sumsq += (double)s[i] * (double)s[i];
        }
        double rms_v = n > 0 ? sqrt(sumsq / n) : 0.0;

        if (xSemaphoreTake(mic_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            /* Keep /mic shape (per-channel) — just mirror L=R from the mono
               AFE output.  Scale to 24-bit effective for legacy dBFS math. */
            int32_t peak_24  = (int32_t)peak_v << 8;
            double  rms_24   = rms_v * 256.0;
            for (int ch = 0; ch < MIC_CHANNELS; ch++) {
                mic_latest.peak[ch] = peak_24;
                mic_latest.rms[ch]  = rms_24;
            }
            mic_latest.seq++;
            mic_latest.updated_us = esp_timer_get_time();

            if (mic_ring && n > 0) {
                uint32_t w = mic_ring_write;
                for (int i = 0; i < n; i++) {
                    mic_ring[w] = s[i];
                    w = (w + 1) % MIC_RING_FRAMES;
                }
                mic_ring_write = w;
                mic_ring_total += n;
            }
            xSemaphoreGive(mic_lock);
        }

        /* Utterance capture.  Only start if we're idle AND have a buffer AND
           previous POST has finished (state back to IDLE). */
        if (res->wakeup_state == WAKENET_DETECTED) {
            s_wakeword_hit++;
            ESP_LOGI(TAG, "wakeword detected (#%d)", s_wakeword_hit);
            wake_beep_trigger(s_wakeword_hit);

            if (s_doa && doa_ring && doa_scratch) {
                if (xSemaphoreTake(mic_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
                    doa_snapshot_recent();
                    xSemaphoreGive(mic_lock);
                    int64_t t0 = esp_timer_get_time();
                    float deg = afe_doa_process(s_doa, doa_scratch);
                    int64_t ms = (esp_timer_get_time() - t0) / 1000;
                    s_last_doa_deg = deg;
                    /* 0° = MIC1 (left) endfire, 180° = MIC2 (right) endfire,
                       90° = broadside (front/back, unresolvable). */
                    ESP_LOGI(TAG, "doa: %.1f° (%lld ms)", deg, (long long)ms);
                }
            }

            if (s_utt_buf && s_utt_state == UTT_IDLE) {
                s_utt_write = 0;
                s_utt_silence_frames = 0;
                s_utt_state = UTT_RECORDING;
                ESP_LOGI(TAG, "utterance capture: start");
            }
        }

        if (s_utt_state == UTT_RECORDING && s_utt_buf) {
            int to_copy = n;
            if (s_utt_write + (uint32_t)to_copy > UTT_MAX_FRAMES) {
                to_copy = (int)(UTT_MAX_FRAMES - s_utt_write);
            }
            if (to_copy > 0) {
                memcpy(&s_utt_buf[s_utt_write], s, to_copy * sizeof(int16_t));
                s_utt_write += (uint32_t)to_copy;
            }

            if (res->vad_state == VAD_SPEECH) {
                s_utt_silence_frames = 0;
            } else {
                s_utt_silence_frames += (uint32_t)n;
            }

            bool hit_max     = s_utt_write >= UTT_MAX_FRAMES;
            bool hit_silence = s_utt_silence_frames >= silence_target &&
                               s_utt_write > (uint32_t)MIC_SAMPLE_RATE / 2; /* need >=500 ms audio */

            if (hit_max || hit_silence) {
                ESP_LOGI(TAG,
                    "utterance capture: end (%s), %u frames (%.1f s)",
                    hit_max ? "max" : "silence",
                    (unsigned)s_utt_write,
                    s_utt_write / (float)MIC_SAMPLE_RATE);
                /* post_task owns s_utt_buf until it flips state back to IDLE.
                   While in POSTING we neither accept new wakes nor write to
                   the buffer. */
                s_utt_state = UTT_POSTING;
                xTaskCreate(&post_task, "whisper_post", 6 * 1024,
                            (void *)(uintptr_t)s_utt_write, 4, NULL);
            }
        }

        if ((tick++ % 50) == 0) {   /* AFE fetches ~every 32 ms → log ~1.5 s */
            const double full_scale = 32768.0;
            double dbfs_rms  = rms_v  > 0 ? 20.0 * log10(rms_v  / full_scale) : -120.0;
            double dbfs_peak = peak_v > 0 ? 20.0 * log10(peak_v / full_scale) : -120.0;
            ESP_LOGI(TAG,
                "afe mono: peak=%5ld (%+6.1f dBFS)  rms=%5.0f (%+6.1f dBFS)",
                (long)peak_v, dbfs_peak, rms_v, dbfs_rms);
        }
        esp_task_wdt_reset();
    }

    esp_task_wdt_delete(NULL);
    vTaskDelete(NULL);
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

    doa_ring = heap_caps_malloc(DOA_RING_FRAMES * 2 * sizeof(int16_t),
                                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    doa_scratch = heap_caps_malloc(DOA_WIN_FRAMES * 2 * sizeof(int16_t),
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!doa_ring || !doa_scratch) {
        ESP_LOGW(TAG, "doa buffers alloc failed; DOA disabled");
    } else {
        memset(doa_ring, 0, DOA_RING_FRAMES * 2 * sizeof(int16_t));
        ESP_LOGI(TAG, "doa_ring: %u stereo frames (%d s) in PSRAM",
                 (unsigned)DOA_RING_FRAMES, DOA_RING_FRAMES / MIC_SAMPLE_RATE);
    }

    esp_err_t err = codec_open();
    if (err != ESP_OK) return err;

    srmodel_list_t *models = esp_srmodel_init("model");
    if (!models) {
        ESP_LOGE(TAG, "esp_srmodel_init failed — model partition missing/empty?");
        return ESP_FAIL;
    }
    char *wn_name = esp_srmodel_filter(models, ESP_WN_PREFIX, NULL);
    ESP_LOGI(TAG, "wakenet model: %s", wn_name ? wn_name : "(none)");

    afe_config_t *afe_config =
        afe_config_init(AFE_INPUT_FORMAT, models, AFE_TYPE_SR, AFE_MODE_LOW_COST);
    if (!afe_config) {
        ESP_LOGE(TAG, "afe_config_init failed");
        return ESP_FAIL;
    }
    s_afe_handle = esp_afe_handle_from_config(afe_config);
    s_afe_data   = s_afe_handle->create_from_config(afe_config);
    afe_config_free(afe_config);
    if (!s_afe_data) {
        ESP_LOGE(TAG, "afe create_from_config failed");
        return ESP_FAIL;
    }

    s_speech_run = 1;
    BaseType_t ok;
    ok = xTaskCreatePinnedToCore(&detect_task, "afe_detect", 8 * 1024,
                                 (void *)s_afe_data, 5, NULL, 1);
    if (ok != pdPASS) return ESP_FAIL;
    ok = xTaskCreatePinnedToCore(&feed_task,   "afe_feed",   8 * 1024,
                                 (void *)s_afe_data, 5, NULL, 0);
    if (ok != pdPASS) return ESP_FAIL;

    return ESP_OK;
}

/* DOA (SRP-PHAT) on the raw 2-ch mic buffer. Separate from start_mic because
   afe_doa_create grabs a chunk of internal DMA-capable heap that the legacy
   esp32-camera driver needs for its DMA descriptor rings. Call this AFTER
   esp_camera_init so the camera gets first pick. */
static void start_doa(void)
{
    if (!doa_ring || !doa_scratch) {
        ESP_LOGW(TAG, "doa: buffers unavailable, skipping init");
        return;
    }
    s_doa = afe_doa_create("MM", MIC_SAMPLE_RATE, 20.0f,
                           DOA_MIC_SPACING, DOA_WIN_FRAMES);
    if (!s_doa) {
        ESP_LOGW(TAG, "afe_doa_create failed; DOA disabled");
    } else {
        ESP_LOGI(TAG, "doa: SRP-PHAT ready (d=%.1f mm, %d-sample win)",
                 DOA_MIC_SPACING * 1000.0f, DOA_WIN_FRAMES);
    }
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

/* ============================================================ */
/*  Log capture + browser view                                  */
/* ============================================================ */
/* Byte ring buffer that mirrors everything ESP_LOGx writes. GET /logs is a
   tiny HTML viewer; GET /log/stream is a chunked plain-text tail that the
   viewer polls, so you can watch wake-word / DOA events from a browser.
   The hook runs on the caller's task (any task); we take a spinlock while
   writing and do NOT call ESP_LOGx from inside it (that would recurse). */
#define LOG_RING_BYTES 16384
static char       s_log_ring[LOG_RING_BYTES];
static volatile uint32_t s_log_write = 0;
static volatile uint64_t s_log_total = 0;        /* total bytes ever written */
static portMUX_TYPE s_log_mux = portMUX_INITIALIZER_UNLOCKED;
static vprintf_like_t s_log_prev_vprintf = NULL;

static int log_tap_vprintf(const char *fmt, va_list args)
{
    char line[256];
    int n = vsnprintf(line, sizeof(line), fmt, args);
    if (n > 0) {
        int m = n < (int)sizeof(line) ? n : (int)sizeof(line) - 1;
        taskENTER_CRITICAL(&s_log_mux);
        uint32_t w = s_log_write;
        for (int i = 0; i < m; i++) {
            s_log_ring[w] = line[i];
            w = (w + 1) % LOG_RING_BYTES;
        }
        s_log_write = w;
        s_log_total += (uint64_t)m;
        taskEXIT_CRITICAL(&s_log_mux);
    }
    /* Forward to the original vprintf so USB-serial-JTAG still carries logs. */
    if (s_log_prev_vprintf) {
        return s_log_prev_vprintf(fmt, args);
    }
    return n;
}

static void log_tap_install(void)
{
    s_log_prev_vprintf = esp_log_set_vprintf(&log_tap_vprintf);
}

/* Copy bytes [from_total, to_total) out of the ring into `out`. Returns bytes
   copied (may be less if the window has already slid past `from_total`). */
static size_t log_read_range(uint64_t from_total, uint64_t to_total,
                             char *out, size_t out_cap)
{
    taskENTER_CRITICAL(&s_log_mux);
    uint64_t total = s_log_total;
    uint32_t w     = s_log_write;
    taskEXIT_CRITICAL(&s_log_mux);

    uint64_t ring_start = total > LOG_RING_BYTES ? total - LOG_RING_BYTES : 0;
    if (to_total > total)     to_total = total;
    if (from_total < ring_start) from_total = ring_start;
    if (from_total >= to_total) return 0;

    uint64_t want = to_total - from_total;
    if (want > out_cap) want = out_cap;

    /* Oldest-first byte in the ring corresponds to total index ring_start, at
       physical index (w - LOG_RING_BYTES + LOG_RING_BYTES) % LOG_RING_BYTES
       when the ring is full, i.e. position `w`. For partial fills, oldest is
       at 0. */
    uint64_t offset_in_ring = from_total - ring_start;
    uint32_t start;
    if (total > LOG_RING_BYTES) {
        start = (uint32_t)((w + offset_in_ring) % LOG_RING_BYTES);
    } else {
        start = (uint32_t)offset_in_ring;
    }

    size_t copied = 0;
    while (copied < want) {
        size_t chunk = want - copied;
        if (start + chunk > LOG_RING_BYTES) chunk = LOG_RING_BYTES - start;
        memcpy(out + copied, &s_log_ring[start], chunk);
        copied += chunk;
        start = (start + chunk) % LOG_RING_BYTES;
    }
    return copied;
}

static esp_err_t logs_page_handler(httpd_req_t *req)
{
    static const char page[] =
        "<!doctype html><html><head><meta charset=utf-8>"
        "<title>sesame logs</title>"
        "<style>body{background:#111;color:#cfc;font-family:ui-monospace,Menlo,monospace;"
        "margin:0;padding:8px;font-size:12px;line-height:1.3;white-space:pre-wrap;}"
        "#bar{position:sticky;top:0;background:#111;padding:4px 0;border-bottom:1px solid #333;}"
        "button{background:#222;color:#cfc;border:1px solid #555;padding:2px 8px;margin-right:6px;}"
        "</style></head><body>"
        "<div id=bar><button onclick=\"paused=!paused;this.textContent=paused?'resume':'pause'\">pause</button>"
        "<button onclick=\"document.getElementById('o').textContent=''\">clear</button>"
        "<span id=st>connecting...</span></div>"
        "<div id=o></div>"
        "<script>"
        "let cursor=0,paused=false,o=document.getElementById('o'),st=document.getElementById('st');"
        "async function poll(){try{"
        " const r=await fetch('/log/stream?from='+cursor);"
        " const t=await r.text();"
        " const nc=r.headers.get('x-log-cursor');"
        " if(nc)cursor=parseInt(nc);"
        " if(t&&!paused){o.textContent+=t;"
        "  if(o.textContent.length>200000)o.textContent=o.textContent.slice(-150000);"
        "  window.scrollTo(0,document.body.scrollHeight);}"
        " st.textContent='cursor='+cursor;"
        "}catch(e){st.textContent='err: '+e;}"
        " setTimeout(poll,1000);}"
        "poll();"
        "</script></body></html>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t log_stream_handler(httpd_req_t *req)
{
    /* Parse ?from=NNN, or default to "last 8 KB". */
    char q[32] = {0};
    uint64_t from = 0;
    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen > 0 && qlen < sizeof(q)) {
        httpd_req_get_url_query_str(req, q, sizeof(q));
        char v[24] = {0};
        if (httpd_query_key_value(q, "from", v, sizeof(v)) == ESP_OK) {
            from = strtoull(v, NULL, 10);
        }
    }

    taskENTER_CRITICAL(&s_log_mux);
    uint64_t total = s_log_total;
    taskEXIT_CRITICAL(&s_log_mux);
    if (from == 0) {
        from = total > 8192 ? total - 8192 : 0;
    }

    static char buf[4096];
    size_t n = log_read_range(from, total, buf, sizeof(buf));

    char cursor_hdr[24];
    snprintf(cursor_hdr, sizeof(cursor_hdr), "%llu", (unsigned long long)(from + n));
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "X-Log-Cursor", cursor_hdr);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, n);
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
    main_cfg.max_uri_handlers = 12;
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
        httpd_uri_t logs = {
            .uri = "/logs", .method = HTTP_GET,
            .handler = logs_page_handler, .user_ctx = NULL,
        };
        httpd_uri_t logstream = {
            .uri = "/log/stream", .method = HTTP_GET,
            .handler = log_stream_handler, .user_ctx = NULL,
        };
        httpd_register_uri_handler(main_httpd, &idx);
        httpd_register_uri_handler(main_httpd, &cap);
        httpd_register_uri_handler(main_httpd, &capb);
        httpd_register_uri_handler(main_httpd, &mic);
        httpd_register_uri_handler(main_httpd, &wav);
        httpd_register_uri_handler(main_httpd, &logs);
        httpd_register_uri_handler(main_httpd, &logstream);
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
    log_tap_install();
    ESP_ERROR_CHECK(nvs_flash_init());
#if CONFIG_SESAME_DIAG_ENABLE
    /* Start diag before any blocking bring-up so the board is reachable
     * even when Wi-Fi/camera/mic init hang. */
    diag_start();
#endif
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

    /* Open the ES8311 speaker handle BEFORE init_camera: the camera driver
     * creates a parallel I2C master on the shared SCCB bus which zombifies
     * every ES8311/IOE handle opened after it (see memory note
     * esp32-camera-sccb-pins-trap). Opening the codec first means the live
     * handle survives; opening it afterwards hits bsp_audio_codec_speaker_init
     * assert at es8311_dev and crash-loops the board. */
    if (wake_beep_start() != ESP_OK) {
        ESP_LOGW(TAG, "wake_beep start failed (continuing silent)");
    }

    if (init_camera() != ESP_OK) {
        ESP_LOGE(TAG, "camera init failed, halting");
        return;
    }
#if CONFIG_SESAME_DIAG_ENABLE
    diag_mic_source_t src = {
        .lock        = mic_lock,
        .ring        = mic_ring,
        .write       = &mic_ring_write,
        .total       = &mic_ring_total,
        .frames      = MIC_RING_FRAMES,
        .sample_rate = MIC_SAMPLE_RATE,
        .raw_ring    = doa_ring,
        .raw_write   = &doa_ring_write,
        .raw_frames  = DOA_RING_FRAMES,
    };
    diag_cmds_register(&src);
#endif
#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
    (void)init_autofocus();
#endif
    start_doa();
    start_http_servers();
    ESP_LOGI(TAG, "ready — camera :81/stream, mic :80/mic");
}
#endif /* !CONFIG_SESAME_MIC_TEST */

#if CONFIG_SESAME_MIC_TEST
/* Mic-only mode: no Wi-Fi, no camera. Levels printed over USB-serial-JTAG. */
void app_main(void)
{
    log_tap_install();
    ESP_ERROR_CHECK(nvs_flash_init());
#if CONFIG_SESAME_DIAG_ENABLE
    diag_start();
#endif
    ESP_LOGI(TAG, "SESAME mic-sanity mode (no Wi-Fi, no camera)");
    if (start_mic() != ESP_OK) {
        ESP_LOGE(TAG, "mic start failed, halting");
        return;
    }
    if (wake_beep_start() != ESP_OK) {
        ESP_LOGW(TAG, "wake_beep start failed (continuing silent)");
    }
    start_doa();
    ESP_LOGI(TAG, "mic-sanity ready; clap near the board to see the levels move");
}
#endif /* CONFIG_SESAME_MIC_TEST */
