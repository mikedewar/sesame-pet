#include <math.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_io_expander.h"

static const char *TAG = "iso_spk";

#define SAMPLE_RATE_HZ   24000
#define TONE_HZ          1000
#define TONE_MS          150           /* short beep */
#define GAP_MS           200           /* gap between beeps */
#define BEEPS            3             /* three beeps total, then stop */
#define VOLUME           25            /* was 80 — much quieter */
#define AMPLITUDE        6000          /* was 20000 — ~10 dB quieter again */
#define FRAME_SAMPLES    512

static void play_sine_ms(esp_codec_dev_handle_t spk, int freq_hz, int ms)
{
    const int total_frames = (SAMPLE_RATE_HZ * ms) / 1000;
    int16_t buf[FRAME_SAMPLES * 2];
    double phase = 0.0;
    const double step = 2.0 * M_PI * (double)freq_hz / (double)SAMPLE_RATE_HZ;

    int frames_left = total_frames;
    while (frames_left > 0) {
        int n = frames_left < FRAME_SAMPLES ? frames_left : FRAME_SAMPLES;
        for (int i = 0; i < n; i++) {
            int16_t s = (int16_t)(sin(phase) * AMPLITUDE);
            buf[2 * i + 0] = s;
            buf[2 * i + 1] = s;
            phase += step;
            if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
        }
        esp_codec_dev_write(spk, buf, n * 2 * sizeof(int16_t));
        frames_left -= n;
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "isolation speaker test: starting");

    ESP_ERROR_CHECK(bsp_io_expander_init());
    vTaskDelay(pdMS_TO_TICKS(100));

    esp_io_expander_handle_t ioe = bsp_get_io_expander_handle();
    if (!ioe) {
        ESP_LOGE(TAG, "no io expander");
        return;
    }

    esp_codec_dev_handle_t spk = bsp_audio_codec_speaker_init();
    if (!spk) {
        ESP_LOGE(TAG, "no speaker codec");
        return;
    }

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel = 2,
        .sample_rate = SAMPLE_RATE_HZ,
    };
    ESP_ERROR_CHECK(esp_codec_dev_open(spk, &fs));
    ESP_ERROR_CHECK(esp_codec_dev_set_out_vol(spk, VOLUME));

    ESP_LOGI(TAG, "PA ON (io expander pin 4)");
    ESP_ERROR_CHECK(esp_io_expander_set_level(ioe, IO_EXPANDER_PIN_NUM_4, 1));
    vTaskDelay(pdMS_TO_TICKS(50));

    for (int i = 0; i < BEEPS; i++) {
        ESP_LOGI(TAG, "beep %d/%d (%d Hz, %d ms, vol=%d)", i + 1, BEEPS, TONE_HZ, TONE_MS, VOLUME);
        play_sine_ms(spk, TONE_HZ, TONE_MS);
        if (i + 1 < BEEPS) vTaskDelay(pdMS_TO_TICKS(GAP_MS));
    }

    ESP_LOGI(TAG, "done; PA OFF; idle forever");
    esp_io_expander_set_level(ioe, IO_EXPANDER_PIN_NUM_4, 0);
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}
