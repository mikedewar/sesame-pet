/* See wake_beep.h. */
#include "wake_beep.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_io_expander.h"

static const char *TAG = "wake_beep";

#define SR              16000
#define CH              2
#define BITS            32
#define VOLUME          80
#define AMPLITUDE       26000

/* "curious_v2" motif: C5 → F5 → A5 (tonic/sub-dominant/sub-mediant),
 * rising lift that reads as inquisitive. Pitches and per-note timing
 * lifted from robot_sounds_v2/curious_v2.wav. */
#define BEEPS_PER_WAKE  3
static const int s_beep_freqs[BEEPS_PER_WAKE]   = { 523, 698, 880 };
static const int s_beep_ms[BEEPS_PER_WAKE]      = { 180, 105, 180 };
static const int s_beep_gap_ms[BEEPS_PER_WAKE-1] = { 40, 25 };

/* NS4150B amp enable sits on IO expander pin 4 (see diag_cmds.c and
 * [[ns4150b-amp-settle-timing]]). Soft-start eats the first ~30 ms of
 * audio after enable, so pre-roll before the first note and tail after
 * the last. */
#define AMP_PRE_ROLL_MS 30
#define AMP_TAIL_MS     50

/* Single sine buffer reused across every note — allocating inside the
 * audio write loop corrupts TLSF under AFE pressure, see memory note
 * sesame-pet-project.md. */
#define SINE_FPC        512
static int32_t s_sine_buf[SINE_FPC * CH];

static esp_codec_dev_handle_t s_spk = NULL;
static SemaphoreHandle_t      s_spk_lock = NULL;
static QueueHandle_t          s_beep_q = NULL;

static esp_err_t spk_ensure_open_locked(void)
{
    if (s_spk) return ESP_OK;
    s_spk = bsp_audio_codec_speaker_init();
    if (!s_spk) {
        ESP_LOGE(TAG, "bsp_audio_codec_speaker_init returned NULL");
        return ESP_FAIL;
    }
    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = BITS,
        .channel         = CH,
        .sample_rate     = SR,
    };
    esp_err_t err = esp_codec_dev_open(s_spk, &fs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spk open: 0x%x", err);
        s_spk = NULL;
        return err;
    }
    esp_codec_dev_set_out_vol(s_spk, VOLUME);
    esp_codec_dev_set_out_mute(s_spk, false);
    return ESP_OK;
}

static esp_err_t amp_set_with_retry(int level)
{
    esp_io_expander_handle_t ioe = bsp_get_io_expander_handle();
    if (!ioe) {
        ESP_LOGW(TAG, "amp: ioe NULL (level=%d)", level);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < 5; attempt++) {
        err = esp_io_expander_set_level(ioe, IO_EXPANDER_PIN_NUM_4, level);
        if (err == ESP_OK) return err;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    ESP_LOGW(TAG, "amp set level=%d: gave up: 0x%x", level, err);
    return err;
}

/* Fills the shared sine buffer and streams it to the codec for `ms`.
 * Caller holds s_spk_lock and has ensured s_spk is open. */
static double write_sine_locked(int ms, int freq_hz)
{
    const size_t bytes = SINE_FPC * CH * sizeof(int32_t);
    static double phase = 0.0;
    const double step = 2.0 * M_PI * (double)freq_hz / (double)SR;
    int64_t t_end = esp_timer_get_time() + (int64_t)ms * 1000;
    double sumsq = 0.0;
    uint64_t nsamp = 0;
    while (esp_timer_get_time() < t_end) {
        for (int i = 0; i < SINE_FPC; i++) {
            double s = sin(phase);
            int16_t s16 = (int16_t)(s * (double)AMPLITUDE);
            int32_t s32 = ((int32_t)s16) << 16;
            s_sine_buf[i * CH + 0] = s32;
            s_sine_buf[i * CH + 1] = s32;
            phase += step;
            if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
            sumsq += (double)s16 * (double)s16;
            nsamp++;
        }
        esp_codec_dev_write(s_spk, s_sine_buf, bytes);
    }
    return nsamp ? sqrt(sumsq / (double)nsamp) : 0.0;
}

static void beep_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "beep_task ready");
    for (;;) {
        int ev;
        if (xQueueReceive(s_beep_q, &ev, portMAX_DELAY) != pdTRUE) continue;

        if (xSemaphoreTake(s_spk_lock, pdMS_TO_TICKS(2000)) != pdTRUE) {
            ESP_LOGW(TAG, "beep wake=%d dropped: spk lock busy", ev);
            continue;
        }

        if (spk_ensure_open_locked() != ESP_OK) {
            xSemaphoreGive(s_spk_lock);
            continue;
        }
        esp_codec_dev_set_out_vol(s_spk, VOLUME);
        esp_codec_dev_set_out_mute(s_spk, false);
        amp_set_with_retry(1);
        vTaskDelay(pdMS_TO_TICKS(AMP_PRE_ROLL_MS));
        for (int b = 0; b < BEEPS_PER_WAKE; b++) {
            ESP_LOGI(TAG, "BEEP wake=%d beep=%d hz=%d start_us=%lld",
                     ev, b, s_beep_freqs[b], esp_timer_get_time());
            (void)write_sine_locked(s_beep_ms[b], s_beep_freqs[b]);
            ESP_LOGI(TAG, "BEEP wake=%d beep=%d end_us=%lld",
                     ev, b, esp_timer_get_time());
            if (b + 1 < BEEPS_PER_WAKE) {
                vTaskDelay(pdMS_TO_TICKS(s_beep_gap_ms[b]));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(AMP_TAIL_MS));
        amp_set_with_retry(0);
        xSemaphoreGive(s_spk_lock);
    }
}

esp_err_t wake_beep_start(void)
{
    if (!s_spk_lock) {
        s_spk_lock = xSemaphoreCreateMutex();
        if (!s_spk_lock) return ESP_ERR_NO_MEM;
    }
    if (!s_beep_q) {
        s_beep_q = xQueueCreate(4, sizeof(int));
        if (!s_beep_q) return ESP_ERR_NO_MEM;
    }

    /* Open eagerly so the first wake doesn't eat ~hundred ms on codec init. */
    if (xSemaphoreTake(s_spk_lock, pdMS_TO_TICKS(2000)) == pdTRUE) {
        esp_err_t err = spk_ensure_open_locked();
        if (err == ESP_OK) {
            /* Make sure the amp starts quiet — the IO expander may already
             * be driving pin 4 high from a prior boot session. */
            amp_set_with_retry(0);
        }
        xSemaphoreGive(s_spk_lock);
        if (err != ESP_OK) return err;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(beep_task, "wake_beep",
                                            4 * 1024, NULL, 6, NULL, 0);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "beep_task create failed");
        return ESP_FAIL;
    }
    return ESP_OK;
}

void wake_beep_trigger(int wake_seq)
{
    if (!s_beep_q) return;
    /* Non-blocking: if the queue is full the previous motif is still
     * playing — drop the new event rather than stalling the AFE fetch. */
    (void)xQueueSend(s_beep_q, &wake_seq, 0);
}

esp_err_t wake_beep_play_sine(int freq_hz, int ms, int volume_pct,
                              double *out_rms_i16)
{
    if (!s_spk_lock) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(s_spk_lock, pdMS_TO_TICKS(5000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = spk_ensure_open_locked();
    if (err != ESP_OK) {
        xSemaphoreGive(s_spk_lock);
        return err;
    }

    if (volume_pct < 0) volume_pct = 0;
    if (volume_pct > 100) volume_pct = 100;
    esp_codec_dev_set_out_vol(s_spk, volume_pct);
    esp_codec_dev_set_out_mute(s_spk, false);
    amp_set_with_retry(1);
    vTaskDelay(pdMS_TO_TICKS(AMP_PRE_ROLL_MS));

    double rms = write_sine_locked(ms, freq_hz);
    if (out_rms_i16) *out_rms_i16 = rms;

    vTaskDelay(pdMS_TO_TICKS(AMP_TAIL_MS));
    amp_set_with_retry(0);
    xSemaphoreGive(s_spk_lock);
    return ESP_OK;
}
