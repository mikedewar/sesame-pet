/* Wake-word → beep isolation test.
 *
 * Opens mic + speaker on the duplex codec, loads esp-sr's WakeNet model
 * ("Hi ESP" per sdkconfig.defaults), and beeps the speaker twice on every
 * wake detection. Runs until either a 60 s cap or CONFIG budget is hit.
 *
 * Pass criteria (host-side verifier, reads serial):
 *   - esp_srmodel_init reports a non-empty model
 *   - AFE feed+fetch tasks start cleanly, no panic
 *   - at least one "WAKE" line is logged before timeout
 *   - every WAKE is followed by a BEEP start/end pair
 */

#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_io_expander.h"

#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "model_path.h"

static const char *TAG = "iso_wake";

#define SR              16000
#define CH              2
#define BITS            32
#define GAIN_DB         42         /* esp-sr reference designs use the full PGA */
#define VOLUME          80
#define AMPLITUDE       26000

/* "curious_v2" motif: C5 → F5 → A5, same as wake_triple / firmware main.
 * Keep in sync with firmware/main/wake_beep.c. */
#define BEEPS_PER_WAKE  3
static const int s_beep_freqs[BEEPS_PER_WAKE]   = { 523, 698, 880 };
static const int s_beep_ms[BEEPS_PER_WAKE]      = { 180, 105, 180 };
static const int s_beep_gap_ms[BEEPS_PER_WAKE-1] = { 40, 25 };

/* NS4150B amp settle times — pre-roll and tail drain. */
#define AMP_PRE_ROLL_MS 30
#define AMP_TAIL_MS     50

/* AFE wants 16-bit input. Our feed layout is RMNM (reference/mic/null/mic)
 * = 4 channels, like the full firmware. */
#define AFE_RAW_CHANNELS   2       /* we have 2 physical mics on this board */
#define AFE_INPUT_FORMAT   "RMNM"

static esp_codec_dev_handle_t s_mic;
static esp_codec_dev_handle_t s_spk;
static esp_io_expander_handle_t s_ioe;

static const esp_afe_sr_iface_t *s_afe = NULL;
static esp_afe_sr_data_t  *s_afe_data = NULL;
static atomic_int s_run      = 1;
static atomic_int s_wake_cnt = 0;

/* A tiny queue of "please beep now" events. The AFE fetch task posts on
 * detection; a dedicated beep task consumes so that fetch latency doesn't
 * suffer from the write_sine blocking call. */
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

static void beep_task(void *arg)
{
    int ev;
    while (atomic_load(&s_run)) {
        if (xQueueReceive(s_beep_q, &ev, pdMS_TO_TICKS(100)) != pdTRUE) continue;
        if (s_ioe) {
            esp_err_t aerr = esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 1);
            ESP_LOGI(TAG, "amp on: 0x%x", aerr);
        }
        vTaskDelay(pdMS_TO_TICKS(AMP_PRE_ROLL_MS));
        for (int b = 0; b < BEEPS_PER_WAKE; b++) {
            ESP_LOGI(TAG, "BEEP wake=%d beep=%d hz=%d start_us=%lld",
                     ev, b, s_beep_freqs[b], esp_timer_get_time());
            write_sine(s_beep_ms[b], s_beep_freqs[b]);
            ESP_LOGI(TAG, "BEEP wake=%d beep=%d end_us=%lld",
                     ev, b, esp_timer_get_time());
            if (b + 1 < BEEPS_PER_WAKE) vTaskDelay(pdMS_TO_TICKS(s_beep_gap_ms[b]));
        }
        vTaskDelay(pdMS_TO_TICKS(AMP_TAIL_MS));
        if (s_ioe) {
            esp_err_t aerr = esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);
            ESP_LOGI(TAG, "amp off: 0x%x", aerr);
        }
    }
    vTaskDelete(NULL);
}

static void feed_task(void *arg)
{
    int chunk = s_afe->get_feed_chunksize(s_afe_data);
    int fch   = s_afe->get_feed_channel_num(s_afe_data);
    (void)fch;  /* governed by AFE_INPUT_FORMAT; must match our layout. */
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
        /* 32-bit stereo codec frames → int16 RMNM (same as the full firmware). */
        for (int i = 0; i < chunk; i++) {
            int16_t L = (int16_t)(dma_buf[i * 2 + 0] >> 16);
            int16_t R = (int16_t)(dma_buf[i * 2 + 1] >> 16);
            i2s_buf[i * 4 + 0] = 0;
            i2s_buf[i * 4 + 1] = L;
            i2s_buf[i * 4 + 2] = 0;
            i2s_buf[i * 4 + 3] = R;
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
            xQueueSend(s_beep_q, &n, 0);
        }
        int64_t now = esp_timer_get_time();
        if (now - last_tick > 5000000) {
            ESP_LOGI(TAG, "listen t=%lld frames=%d vad_speech=%d wakes=%d",
                     now, frames, vad_speech, atomic_load(&s_wake_cnt));
            last_tick = now;
            frames = 0;
            vad_speech = 0;
        }
    }
    vTaskDelete(NULL);
}

void app_main(void)
{
    ESP_LOGI(TAG, "wake_beep start (SR=%d BITS=%d CH=%d)", SR, BITS, CH);

    ESP_ERROR_CHECK(bsp_io_expander_init());
    vTaskDelay(pdMS_TO_TICKS(100));
    s_ioe = bsp_get_io_expander_handle();
    if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);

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

    srmodel_list_t *models = esp_srmodel_init("model");
    if (!models) { ESP_LOGE(TAG, "esp_srmodel_init failed (model partition empty?)"); return; }
    char *wn = esp_srmodel_filter(models, ESP_WN_PREFIX, NULL);
    ESP_LOGI(TAG, "wakenet model: %s", wn ? wn : "(none)");
    if (!wn) { ESP_LOGE(TAG, "no wakenet model; aborting"); return; }

    afe_config_t *cfg = afe_config_init(AFE_INPUT_FORMAT, models, AFE_TYPE_SR, AFE_MODE_LOW_COST);
    if (!cfg) { ESP_LOGE(TAG, "afe_config_init failed"); return; }
    s_afe = esp_afe_handle_from_config(cfg);
    s_afe_data = s_afe->create_from_config(cfg);
    afe_config_free(cfg);
    if (!s_afe_data) { ESP_LOGE(TAG, "afe create_from_config failed"); return; }
    ESP_LOGI(TAG, "AFE ready; listening for wakeword");

    s_beep_q = xQueueCreate(4, sizeof(int));

    xTaskCreatePinnedToCore(beep_task,  "beep",  8192, NULL, 6,  NULL, 0);
    xTaskCreatePinnedToCore(feed_task,  "feed",  8192, NULL, 5,  NULL, 0);
    xTaskCreatePinnedToCore(fetch_task, "fetch", 8192, NULL, 5,  NULL, 1);

    /* Boot self-test: fire two fake wakes (1s and 4s in) so we prove the
     * speaker path works end-to-end without the user needing to say the
     * wake-word. No camera in this isolation, so if these are silent then
     * the amp path itself is broken. */
    vTaskDelay(pdMS_TO_TICKS(1000));
    int bootwake = -1;
    xQueueSend(s_beep_q, &bootwake, 0);
    ESP_LOGI(TAG, "BOOT self-test 1: queued fake wake=-1");
    vTaskDelay(pdMS_TO_TICKS(3000));
    bootwake = -2;
    xQueueSend(s_beep_q, &bootwake, 0);
    ESP_LOGI(TAG, "BOOT self-test 2: queued fake wake=-2");
}
