/* Volume-sweep loopback: five levels from "current quiet" up to 80% of max.
 * For each level, play three 150 ms beeps separated by 200 ms silent gaps,
 * then 600 ms of silence between levels so the verifier can slice bands.
 *
 * The mic logs RMS/peak every ~50 ms with a `play=0/1` tag and a `level=N`
 * tag so the host-side verifier can:
 *   - confirm every level's play band is >5 dB above the silent floor
 *   - confirm per-level median play RMS rises monotonically across levels
 *   - measure the gap between successive beeps against the configured 200 ms
 */

#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_io_expander.h"

static const char *TAG = "iso_vol";

#define SR              16000
#define CH              2
#define BITS            32
#define TONE_HZ         1000
#define GAIN_DB         42

#define BEEP_MS         600
#define GAP_MS          500    /* silence between beeps within a level */
#define LEVEL_GAP_MS    1000   /* silence between levels */
#define BEEPS_PER_LEVEL 2

/* Five levels: current-quiet (30, 6000) → 80% of max.
 * Hardware max: vol=100, i16 amp=32767. 80% means vol~=80, amp~=26000. */
#define N_LEVELS 5
static const struct { int vol; int amp; } LEVELS[N_LEVELS] = {
    { 30,  6000 },   /* 0: current baseline */
    { 45, 10000 },
    { 60, 15000 },
    { 70, 20000 },
    { 80, 26000 },   /* 4: 80% of max */
};

static esp_codec_dev_handle_t s_mic;
static esp_codec_dev_handle_t s_spk;
static esp_io_expander_handle_t s_ioe;
static atomic_int s_play   = 0;   /* 1 while a beep is being written */
static atomic_int s_level  = -1;  /* 0..N_LEVELS-1, -1 before/after sweep */
static atomic_bool s_done  = false;

static void write_sine(int amp_i16, int ms)
{
    const int frames_per_chunk = 512;
    const size_t bytes = frames_per_chunk * CH * (BITS / 8);
    int32_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_DEFAULT);
    if (!buf) return;
    static double phase = 0.0;
    const double step = 2.0 * M_PI * (double)TONE_HZ / (double)SR;
    int64_t t_end = esp_timer_get_time() + (int64_t)ms * 1000;
    while (esp_timer_get_time() < t_end) {
        for (int i = 0; i < frames_per_chunk; i++) {
            int16_t s16 = (int16_t)(sin(phase) * (double)amp_i16);
            int32_t s32 = ((int32_t)s16) << 16;
            buf[i * CH + 0] = s32;
            buf[i * CH + 1] = s32;
            phase += step;
            if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
        }
        esp_codec_dev_write(s_spk, buf, bytes);
    }
    free(buf);
}

static void speaker_task(void *arg)
{
    for (int lv = 0; lv < N_LEVELS; lv++) {
        atomic_store(&s_level, lv);
        esp_codec_dev_set_out_vol(s_spk, LEVELS[lv].vol);
        ESP_LOGI(TAG, "LEVEL idx=%d vol=%d amp=%d", lv, LEVELS[lv].vol, LEVELS[lv].amp);

        for (int b = 0; b < BEEPS_PER_LEVEL; b++) {
            atomic_store(&s_play, 1);
            if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 1);
            ESP_LOGI(TAG, "BEEP idx=%d beep=%d start_us=%lld", lv, b, esp_timer_get_time());
            write_sine(LEVELS[lv].amp, BEEP_MS);
            ESP_LOGI(TAG, "BEEP idx=%d beep=%d end_us=%lld",   lv, b, esp_timer_get_time());
            atomic_store(&s_play, 0);
            if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);
            if (b + 1 < BEEPS_PER_LEVEL) vTaskDelay(pdMS_TO_TICKS(GAP_MS));
        }

        if (lv + 1 < N_LEVELS) vTaskDelay(pdMS_TO_TICKS(LEVEL_GAP_MS));
    }

    atomic_store(&s_level, -1);
    atomic_store(&s_done, true);
    ESP_LOGI(TAG, "DONE; PA OFF; idle forever");
    if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);
    vTaskDelete(NULL);
}

#define MIC_FRAME_SAMPLES 128
#define REPORT_EVERY_FRAMES 6   /* 128*6/16000 ≈ 48 ms */

static void mic_task(void *arg)
{
    const size_t bytes = MIC_FRAME_SAMPLES * CH * (BITS / 8);
    int32_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_DEFAULT);
    if (!buf) { ESP_LOGE(TAG, "mic malloc"); vTaskDelete(NULL); return; }
    double sumsq = 0; int32_t peak = 0; int accum = 0;

    while (!atomic_load(&s_done)) {
        esp_err_t err = esp_codec_dev_read(s_mic, buf, bytes);
        if (err != ESP_OK) { ESP_LOGE(TAG, "mic read 0x%x", err); break; }
        for (int i = 0; i < MIC_FRAME_SAMPLES * CH; i++) {
            int32_t s = buf[i];
            int32_t a = s < 0 ? -s : s;
            if (a > peak) peak = a;
            double n = (double)s / 2147483648.0;
            sumsq += n * n;
        }
        accum++;
        if (accum >= REPORT_EVERY_FRAMES) {
            int total = MIC_FRAME_SAMPLES * CH * accum;
            double rms = sqrt(sumsq / total);
            double rms_db = rms > 0 ? 20.0 * log10(rms) : -120.0;
            double p = (double)peak / 2147483648.0;
            double pk_db = p > 0 ? 20.0 * log10(p) : -120.0;
            ESP_LOGI(TAG, "mic t=%lld rms=%+6.1f peak=%+6.1f play=%d level=%d",
                     esp_timer_get_time(), rms_db, pk_db,
                     atomic_load(&s_play), atomic_load(&s_level));
            accum = 0; sumsq = 0; peak = 0;
        }
    }
    ESP_LOGI(TAG, "mic task exit");
    vTaskDelete(NULL);
}

void app_main(void)
{
    ESP_LOGI(TAG, "volsweep start (SR=%d BITS=%d CH=%d levels=%d beep_ms=%d gap_ms=%d)",
             SR, BITS, CH, N_LEVELS, BEEP_MS, GAP_MS);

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
    esp_codec_dev_set_out_vol(s_spk, LEVELS[0].vol);
    esp_codec_dev_set_out_mute(s_spk, false);
    ESP_ERROR_CHECK(esp_codec_dev_open(s_spk, &fs));
    ESP_LOGI(TAG, "both codecs open");

    xTaskCreatePinnedToCore(mic_task,     "mic", 8192, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(speaker_task, "spk", 8192, NULL, 5, NULL, 1);
}
