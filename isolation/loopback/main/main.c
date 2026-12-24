#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_io_expander.h"

static const char *TAG = "iso_loop";

/* Match mic + speaker to the same I2S format so neither reconfigures the
 * live duplex channel. Same choice the main firmware converged on. */
#define SR              16000
#define CH              2
#define BITS            32

#define TONE_HZ         1000
#define VOLUME_PCT      30             /* was 85 — much quieter */
#define AMPLITUDE_I16   6000           /* was 20000 */
#define GAIN_DB         42

#define FRAME_SAMPLES   256
#define PHASE_MS        1500           /* alternate silence / play for 1.5 s each */
#define CYCLES          3              /* three play/silent cycles then stop */

static esp_codec_dev_handle_t s_mic;
static esp_codec_dev_handle_t s_spk;
static esp_io_expander_handle_t s_ioe;

static atomic_bool s_playing = false;
static atomic_bool s_done = false;

static void speaker_task(void *arg)
{
    const int frames_per_chunk = 512;
    const size_t bytes = frames_per_chunk * CH * (BITS / 8);
    int32_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_DEFAULT);
    double phase = 0.0;
    const double step = 2.0 * M_PI * (double)TONE_HZ / (double)SR;

    for (int c = 0; c < CYCLES; c++) {
        /* SILENCE phase */
        ESP_LOGI(TAG, "phase=SILENCE (%d/%d)", c + 1, CYCLES);
        atomic_store(&s_playing, false);
        if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);
        vTaskDelay(pdMS_TO_TICKS(PHASE_MS));

        /* PLAY phase */
        ESP_LOGI(TAG, "phase=PLAY (%d/%d, vol=%d)", c + 1, CYCLES, VOLUME_PCT);
        atomic_store(&s_playing, true);
        if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 1);

        int64_t t_end = esp_timer_get_time() + (int64_t)PHASE_MS * 1000;
        while (esp_timer_get_time() < t_end) {
            for (int i = 0; i < frames_per_chunk; i++) {
                int16_t s16 = (int16_t)(sin(phase) * (double)AMPLITUDE_I16);
                int32_t s32 = ((int32_t)s16) << 16;
                buf[i * CH + 0] = s32;
                buf[i * CH + 1] = s32;
                phase += step;
                if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
            }
            esp_codec_dev_write(s_spk, buf, bytes);
        }
    }

    ESP_LOGI(TAG, "phase=DONE; PA OFF; idle forever");
    atomic_store(&s_playing, false);
    if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);
    atomic_store(&s_done, true);
    vTaskDelete(NULL);
}

static void mic_task(void *arg)
{
    const size_t bytes = FRAME_SAMPLES * CH * (BITS / 8);
    int32_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_DEFAULT);
    double sumsq = 0;
    int32_t peak = 0;
    int accum = 0;
    const int report_every = SR / FRAME_SAMPLES / 5;  /* ~200 ms */

    while (!atomic_load(&s_done)) {
        esp_err_t err = esp_codec_dev_read(s_mic, buf, bytes);
        if (err != ESP_OK) { ESP_LOGE(TAG, "mic read: 0x%x", err); break; }

        for (int i = 0; i < FRAME_SAMPLES * CH; i++) {
            int32_t s = buf[i];
            int32_t a = s < 0 ? -s : s;
            if (a > peak) peak = a;
            double n = (double)s / 2147483648.0;
            sumsq += n * n;
        }
        accum++;
        if (accum >= report_every) {
            int total = FRAME_SAMPLES * CH * accum;
            double rms = sqrt(sumsq / total);
            double rms_dbfs = rms > 0 ? 20.0 * log10(rms) : -120.0;
            double p = (double)peak / 2147483648.0;
            double peak_dbfs = p > 0 ? 20.0 * log10(p) : -120.0;
            ESP_LOGI(TAG, "mic rms=%+6.1f peak=%+6.1f playing=%d",
                     rms_dbfs, peak_dbfs, atomic_load(&s_playing) ? 1 : 0);
            accum = 0; sumsq = 0; peak = 0;
        }
    }
    ESP_LOGI(TAG, "mic task exit");
    vTaskDelete(NULL);
}

void app_main(void)
{
    ESP_LOGI(TAG, "isolation loopback test: starting (SR=%d, BITS=%d, CH=%d)", SR, BITS, CH);

    ESP_ERROR_CHECK(bsp_io_expander_init());
    vTaskDelay(pdMS_TO_TICKS(100));
    s_ioe = bsp_get_io_expander_handle();
    /* Start with PA OFF so boot doesn't beep. */
    if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);

    /* Open MIC first (owns the BSP I2S init). */
    s_mic = bsp_audio_codec_microphone_init();
    if (!s_mic) { ESP_LOGE(TAG, "mic init NULL"); return; }
    esp_codec_dev_set_in_gain(s_mic, (float)GAIN_DB);
    esp_codec_dev_sample_info_t fs = { .bits_per_sample = BITS, .channel = CH, .sample_rate = SR };
    ESP_ERROR_CHECK(esp_codec_dev_open(s_mic, &fs));
    ESP_LOGI(TAG, "mic open: %d Hz %dch %d-bit gain=%d dB", SR, CH, BITS, GAIN_DB);

    /* Then speaker, same format so no reconfig fight. */
    s_spk = bsp_audio_codec_speaker_init();
    if (!s_spk) { ESP_LOGE(TAG, "spk init NULL"); return; }
    esp_codec_dev_set_out_vol(s_spk, VOLUME_PCT);
    esp_codec_dev_set_out_mute(s_spk, false);
    ESP_ERROR_CHECK(esp_codec_dev_open(s_spk, &fs));
    ESP_LOGI(TAG, "spk open: %d Hz %dch %d-bit vol=%d%%", SR, CH, BITS, VOLUME_PCT);

    xTaskCreatePinnedToCore(mic_task,      "mic",      8192, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(speaker_task,  "spk",      8192, NULL, 5, NULL, 1);
}
