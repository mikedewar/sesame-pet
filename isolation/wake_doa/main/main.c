/* Wake-DOA: mic + speaker + WakeNet + SRP-PHAT angle on each wake.
 *
 * Same shape as wake_triple, minus the camera. The feed task calls
 * esp_doa_process on every 1024-sample stereo chunk (SRP-PHAT is
 * stateful — see memory esp-sr-afe-doa-wrapper-broken), and the
 * latest returned angle is stashed into an atomic. On every WAKENET
 * detection the fetch task reads that atomic and logs it before the
 * beep fires.
 *
 * Geometry:  0° = MIC1 (left) endfire, 180° = MIC2 (right) endfire,
 *            90° = broadside (front/back ambiguous with 2 collinear mics).
 * Mic spacing 32 mm (Waveshare ESP32-S3-CAM board).
 *
 * Pass criteria (verify.py, reads serial):
 *   - AFE ready + DOA ready lines present
 *   - periodic "listen" lines with frames>0 (AFE actually fed)
 *   - ≥1 WAKE line (operator must say "Hi ESP" during capture)
 *   - every WAKE has a matching "doa:" line within 0..180°
 *   - every WAKE has BEEPS_PER_WAKE start/end pairs
 *   - no panic
 */

#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_io_expander.h"

#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "esp_doa.h"
#include "model_path.h"

static const char *TAG = "iso_wd";

#define SR              16000
#define CH              2
#define BITS            32
#define GAIN_DB         42
#define VOLUME          80
#define AMPLITUDE       26000
#define BEEPS_PER_WAKE  3

/* "curious_v2" motif: rising C5 → F5 → A5 (C-major tonic/sub-dominant/sub-mediant).
 * Pitches and per-note timing lifted from robot_sounds_v2/curious_v2.wav. */
static const int s_beep_freqs[BEEPS_PER_WAKE]   = { 523, 698, 880 };
static const int s_beep_ms[BEEPS_PER_WAKE]      = { 180, 105, 180 };
static const int s_beep_gap_ms[BEEPS_PER_WAKE-1] = { 40, 25 };

/* AFE wants 16-bit input; RMNM = reference/mic/null/mic interleaved. */
#define AFE_RAW_CHANNELS   4
#define AFE_INPUT_FORMAT   "RMNM"

/* DOA runs once per AFE feed chunk (1024 samples @16kHz = 64 ms). The
 * library is stateful: early calls return in ~0 us while it fills its
 * internal accumulator, then each call runs a real search (~10–50 ms). */
#define DOA_WIN_FRAMES   1024
#define DOA_MIC_SPACING  0.032f   /* metres */

/* SRP-PHAT is stateful — must be called every feed chunk so its internal
 * ring accumulates (see memory: esp-sr-afe-doa-wrapper-broken). We feed
 * L/R chunk-at-a-time from feed_task and stash the latest returned angle
 * into an atomic; fetch_task reads it on wake. */
static int16_t *s_doa_left  = NULL;        /* chunk-sized scratch, L */
static int16_t *s_doa_right = NULL;        /* chunk-sized scratch, R */
static doa_handle_t *s_doa = NULL;
static _Atomic int    s_doa_deg_x100 = -1; /* latest angle * 100, -1=none yet */
static _Atomic int    s_doa_calls    = 0;  /* calls since boot */
static _Atomic int    s_doa_dur_max  = 0;  /* max call duration seen (us) */

static esp_codec_dev_handle_t s_mic;
static esp_codec_dev_handle_t s_spk;
static esp_io_expander_handle_t s_ioe;

static const esp_afe_sr_iface_t *s_afe = NULL;
static esp_afe_sr_data_t *s_afe_data = NULL;

static atomic_int  s_run      = 1;
static atomic_int  s_wake_cnt = 0;
static atomic_int  s_beep_cnt = 0;

static QueueHandle_t s_beep_q;

#define SINE_FPC 512
static int32_t s_sine_buf[SINE_FPC * CH];


static void write_sine(int ms, int freq_hz)
{
    const size_t bytes = SINE_FPC * CH * sizeof(int32_t);
    static double phase = 0.0;
    const double step = 2.0 * M_PI * (double)freq_hz / (double)SR;
    int64_t t_end = esp_timer_get_time() + (int64_t)ms * 1000;
    while (esp_timer_get_time() < t_end) {
        for (int i = 0; i < SINE_FPC; i++) {
            int16_t s16 = (int16_t)(sin(phase) * (double)AMPLITUDE);
            int32_t s32 = ((int32_t)s16) << 16;
            s_sine_buf[i * CH + 0] = s32;
            s_sine_buf[i * CH + 1] = s32;
            phase += step;
            if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
        }
        esp_codec_dev_write(s_spk, s_sine_buf, bytes);
    }
}

static esp_err_t amp_set_with_retry(int level, const char *where, int wake)
{
    if (!s_ioe) {
        ESP_LOGW(TAG, "AMP %s level=%d wake=%d: ioe NULL", where, level, wake);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < 5; attempt++) {
        err = esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, level);
        if (err == ESP_OK) {
            if (attempt > 0) ESP_LOGW(TAG, "AMP %s level=%d wake=%d: ok after %d retries",
                                      where, level, wake, attempt);
            return err;
        }
        ESP_LOGE(TAG, "AMP %s level=%d wake=%d attempt=%d err=0x%x (%s)",
                 where, level, wake, attempt, err, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    ESP_LOGE(TAG, "AMP %s level=%d wake=%d: giving up after 5 attempts", where, level, wake);
    return err;
}

static void beep_task(void *arg)
{
    int ev;
    ESP_LOGI(TAG, "beep_task: entered, ready");
    while (atomic_load(&s_run)) {
        if (xQueueReceive(s_beep_q, &ev, pdMS_TO_TICKS(100)) != pdTRUE) continue;
        atomic_fetch_add(&s_beep_cnt, 1);
        amp_set_with_retry(1, "on", ev);
        /* NS4150B settle: see [[ns4150b-amp-settle-timing]] */
        vTaskDelay(pdMS_TO_TICKS(30));
        for (int b = 0; b < BEEPS_PER_WAKE; b++) {
            ESP_LOGI(TAG, "BEEP wake=%d beep=%d hz=%d start_us=%lld",
                     ev, b, s_beep_freqs[b], esp_timer_get_time());
            write_sine(s_beep_ms[b], s_beep_freqs[b]);
            ESP_LOGI(TAG, "BEEP wake=%d beep=%d end_us=%lld",   ev, b, esp_timer_get_time());
            if (b + 1 < BEEPS_PER_WAKE) vTaskDelay(pdMS_TO_TICKS(s_beep_gap_ms[b]));
        }
        vTaskDelay(pdMS_TO_TICKS(50));
        amp_set_with_retry(0, "off", ev);
    }
    vTaskDelete(NULL);
}

static void feed_task(void *arg)
{
    int chunk = s_afe->get_feed_chunksize(s_afe_data);
    int fch   = s_afe->get_feed_channel_num(s_afe_data);
    (void)fch;
    ESP_LOGI(TAG, "feed_task: chunk=%d fch=%d", chunk, fch);

    const size_t raw_bytes = (size_t)chunk * sizeof(int16_t) * AFE_RAW_CHANNELS;
    int16_t *i2s_buf = heap_caps_malloc(raw_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    const size_t dma_bytes = (size_t)chunk * sizeof(int32_t) * CH;
    int32_t *dma_buf = heap_caps_malloc(dma_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);

    if (!i2s_buf || !dma_buf) {
        ESP_LOGE(TAG, "feed_task alloc failed i2s=%p dma=%p", i2s_buf, dma_buf);
        vTaskDelete(NULL); return;
    }

    while (atomic_load(&s_run)) {
        esp_err_t err = esp_codec_dev_read(s_mic, dma_buf, dma_bytes);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "feed read 0x%x", err);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        for (int i = 0; i < chunk; i++) {
            int16_t L = (int16_t)(dma_buf[i * 2 + 0] >> 16);
            int16_t R = (int16_t)(dma_buf[i * 2 + 1] >> 16);
            i2s_buf[i * 4 + 0] = 0;
            i2s_buf[i * 4 + 1] = L;
            i2s_buf[i * 4 + 2] = 0;
            i2s_buf[i * 4 + 3] = R;
        }
        /* SRP-PHAT is stateful: feed it every chunk so its internal ring
         * accumulates. Early calls return in ~0 us with a default angle;
         * once state is warm, each call runs a real search (~10–50 ms). */
        if (s_doa && s_doa_left && s_doa_right && chunk == DOA_WIN_FRAMES) {
            for (int i = 0; i < chunk; i++) {
                s_doa_left[i]  = (int16_t)(dma_buf[i * 2 + 0] >> 16);
                s_doa_right[i] = (int16_t)(dma_buf[i * 2 + 1] >> 16);
            }
            int64_t t0 = esp_timer_get_time();
            float deg = esp_doa_process(s_doa, s_doa_left, s_doa_right);
            int64_t dur = esp_timer_get_time() - t0;
            atomic_store(&s_doa_deg_x100, (int)(deg * 100.0f));
            atomic_fetch_add(&s_doa_calls, 1);
            int prev_max = atomic_load(&s_doa_dur_max);
            if ((int)dur > prev_max) atomic_store(&s_doa_dur_max, (int)dur);
        }
        s_afe->feed(s_afe_data, i2s_buf);
    }
    free(i2s_buf); free(dma_buf);
    vTaskDelete(NULL);
}

static void fetch_task(void *arg)
{
    int64_t last_tick = esp_timer_get_time();
    int frames = 0;
    int vad_speech = 0;
    while (atomic_load(&s_run)) {
        afe_fetch_result_t *res = s_afe->fetch(s_afe_data);
        if (!res) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
        if (res->ret_value != ESP_OK) continue;
        frames++;
        if (res->vad_state == VAD_SPEECH) vad_speech++;
        if (res->wakeup_state == WAKENET_DETECTED) {
            int n = atomic_fetch_add(&s_wake_cnt, 1) + 1;
            ESP_LOGI(TAG, "WAKE t=%lld wake=%d", esp_timer_get_time(), n);

            /* SRP-PHAT runs continuously in feed_task; here we just read
             * the latest cached angle. Also log call count + max dur so we
             * can see when the algorithm actually starts doing work. */
            int deg_x100   = atomic_load(&s_doa_deg_x100);
            int doa_calls  = atomic_load(&s_doa_calls);
            int dur_max_us = atomic_load(&s_doa_dur_max);
            if (deg_x100 >= 0) {
                ESP_LOGI(TAG, "doa wake=%d deg=%.1f calls=%d dur_max_us=%d",
                         n, deg_x100 / 100.0f, doa_calls, dur_max_us);
            } else {
                ESP_LOGW(TAG, "doa wake=%d: no DOA result yet (calls=%d)",
                         n, doa_calls);
            }

            xQueueSend(s_beep_q, &n, 0);
        }
        int64_t now = esp_timer_get_time();
        if (now - last_tick > 5000000) {
            ESP_LOGI(TAG, "listen t=%lld frames=%d vad_speech=%d wakes=%d beeps=%d",
                     now, frames, vad_speech,
                     atomic_load(&s_wake_cnt), atomic_load(&s_beep_cnt));
            last_tick = now;
            frames = 0;
            vad_speech = 0;
        }
    }
    vTaskDelete(NULL);
}

void app_main(void)
{
    ESP_LOGI(TAG, "wake_doa start (SR=%d BITS=%d CH=%d, mic spacing=%.1f mm)",
             SR, BITS, CH, DOA_MIC_SPACING * 1000.0f);

    ESP_ERROR_CHECK(bsp_io_expander_init());
    vTaskDelay(pdMS_TO_TICKS(100));
    s_ioe = bsp_get_io_expander_handle();
    ESP_LOGI(TAG, "ioe handle=%p", s_ioe);
    amp_set_with_retry(0, "boot", -1);

    s_mic = bsp_audio_codec_microphone_init();
    if (!s_mic) { ESP_LOGE(TAG, "mic init NULL"); return; }
    esp_codec_dev_set_in_gain(s_mic, (float)GAIN_DB);
    esp_codec_dev_sample_info_t fs = { .bits_per_sample = BITS, .channel = CH, .sample_rate = SR };
    ESP_ERROR_CHECK(esp_codec_dev_open(s_mic, &fs));

    s_spk = bsp_audio_codec_speaker_init();
    if (!s_spk) { ESP_LOGE(TAG, "spk init NULL"); return; }
    esp_codec_dev_set_out_vol(s_spk, VOLUME);
    esp_codec_dev_set_out_mute(s_spk, false);
    ESP_ERROR_CHECK(esp_codec_dev_open(s_spk, &fs));
    ESP_LOGI(TAG, "mic+spk open, gain=%d vol=%d", GAIN_DB, VOLUME);

    /* DOA L/R scratch in PSRAM. Allocate before AFE so a failure here
     * keeps the rest of the harness alive. */
    s_doa_left  = heap_caps_malloc(DOA_WIN_FRAMES * sizeof(int16_t),
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_doa_right = heap_caps_malloc(DOA_WIN_FRAMES * sizeof(int16_t),
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_doa_left || !s_doa_right) {
        ESP_LOGW(TAG, "doa scratch alloc failed; DOA disabled");
    } else {
        ESP_LOGI(TAG, "doa scratch: %d samples L+R in PSRAM", DOA_WIN_FRAMES);
    }

    srmodel_list_t *models = esp_srmodel_init("model");
    if (!models) { ESP_LOGE(TAG, "esp_srmodel_init failed (model partition empty?)"); return; }
    char *wn = esp_srmodel_filter(models, ESP_WN_PREFIX, NULL);
    ESP_LOGI(TAG, "wakenet model: %s", wn ? wn : "(none)");
    if (!wn) { ESP_LOGE(TAG, "no wakenet model; aborting"); return; }

    afe_config_t *afe_cfg = afe_config_init(AFE_INPUT_FORMAT, models, AFE_TYPE_SR, AFE_MODE_LOW_COST);
    if (!afe_cfg) { ESP_LOGE(TAG, "afe_config_init failed"); return; }
    afe_cfg->wakenet_mode = DET_MODE_95;
    ESP_LOGI(TAG, "wakenet_mode forced to DET_MODE_95 (single-channel aggressive)");
    s_afe = esp_afe_handle_from_config(afe_cfg);
    s_afe_data = s_afe->create_from_config(afe_cfg);
    afe_config_free(afe_cfg);
    if (!s_afe_data) { ESP_LOGE(TAG, "afe create_from_config failed"); return; }
    ESP_LOGI(TAG, "AFE ready; listening for wakeword");

    if (s_doa_left && s_doa_right) {
        s_doa = esp_doa_create(SR, 20.0f, DOA_MIC_SPACING, DOA_WIN_FRAMES);
        if (!s_doa) {
            ESP_LOGW(TAG, "esp_doa_create failed; DOA disabled");
        } else {
            ESP_LOGI(TAG, "DOA ready: SRP-PHAT (d=%.1f mm, %d-sample win)",
                     DOA_MIC_SPACING * 1000.0f, DOA_WIN_FRAMES);
        }
    }

    s_beep_q = xQueueCreate(4, sizeof(int));

    xTaskCreatePinnedToCore(beep_task,  "beep",  8192, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(feed_task,  "feed",  8192, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(fetch_task, "fetch", 8192, NULL, 5, NULL, 1);
}
