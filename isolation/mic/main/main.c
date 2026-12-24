#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"

static const char *TAG = "iso_mic";

#define MIC_SAMPLE_RATE  16000
#define MIC_CHANNELS     2
#define MIC_BITS         32
#define MIC_FRAMES       512
#define MIC_GAIN_DB      42

void app_main(void)
{
    ESP_LOGI(TAG, "isolation mic test: starting");

    ESP_ERROR_CHECK(bsp_io_expander_init());
    vTaskDelay(pdMS_TO_TICKS(100));

    esp_codec_dev_handle_t mic = bsp_audio_codec_microphone_init();
    if (!mic) { ESP_LOGE(TAG, "no mic codec"); return; }

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = MIC_BITS,
        .channel = MIC_CHANNELS,
        .sample_rate = MIC_SAMPLE_RATE,
    };
    esp_err_t err = esp_codec_dev_set_in_gain(mic, (float)MIC_GAIN_DB);
    if (err != ESP_OK) ESP_LOGW(TAG, "set_in_gain: 0x%x", err);
    ESP_ERROR_CHECK(esp_codec_dev_open(mic, &fs));
    ESP_LOGI(TAG, "mic open: %d Hz / %dch / %d-bit, gain=%d dB",
             MIC_SAMPLE_RATE, MIC_CHANNELS, MIC_BITS, MIC_GAIN_DB);

    const size_t bytes = MIC_FRAMES * MIC_CHANNELS * (MIC_BITS / 8);
    int32_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_DEFAULT);
    if (!buf) { ESP_LOGE(TAG, "alloc failed"); return; }

    const int report_every = MIC_SAMPLE_RATE / MIC_FRAMES / 2;  // ~every 500ms
    int accum = 0;
    double sumsq[MIC_CHANNELS] = {0};
    int32_t peak[MIC_CHANNELS] = {0};
    int total_frames = 0;

    while (1) {
        err = esp_codec_dev_read(mic, buf, bytes);
        if (err != ESP_OK) { ESP_LOGE(TAG, "read: 0x%x", err); break; }

        for (int i = 0; i < MIC_FRAMES; i++) {
            for (int c = 0; c < MIC_CHANNELS; c++) {
                int32_t s = buf[i * MIC_CHANNELS + c];
                int32_t a = s < 0 ? -s : s;
                if (a > peak[c]) peak[c] = a;
                double n = (double)s / 2147483648.0;
                sumsq[c] += n * n;
            }
        }
        total_frames += MIC_FRAMES;
        accum++;

        if (accum >= report_every) {
            double rms_dbfs[MIC_CHANNELS];
            double peak_dbfs[MIC_CHANNELS];
            for (int c = 0; c < MIC_CHANNELS; c++) {
                double rms = sqrt(sumsq[c] / total_frames);
                rms_dbfs[c] = rms > 0 ? 20.0 * log10(rms) : -120.0;
                double p = (double)peak[c] / 2147483648.0;
                peak_dbfs[c] = p > 0 ? 20.0 * log10(p) : -120.0;
            }
            ESP_LOGI(TAG, "L: rms=%+6.1f dBFS peak=%+6.1f dBFS   R: rms=%+6.1f dBFS peak=%+6.1f dBFS",
                     rms_dbfs[0], peak_dbfs[0], rms_dbfs[1], peak_dbfs[1]);
            accum = 0;
            total_frames = 0;
            sumsq[0] = sumsq[1] = 0;
            peak[0] = peak[1] = 0;
        }
    }
}
