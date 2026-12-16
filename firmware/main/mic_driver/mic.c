#include "mic.h"

#include "bsp/esp-bsp.h"
#include "esp_log.h"

static const char *TAG = "mic";

static esp_codec_dev_handle_t s_mic = NULL;

esp_err_t mic_init(void)
{
    s_mic = bsp_audio_codec_microphone_init();
    if (!s_mic) {
        ESP_LOGE(TAG, "bsp_audio_codec_microphone_init() returned NULL");
        return ESP_FAIL;
    }

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = MIC_BITS,
        .channel         = MIC_CHANNELS,
        .sample_rate     = MIC_SAMPLE_HZ,
    };

    esp_err_t err = esp_codec_dev_set_in_gain(s_mic, 42.0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "set_in_gain failed: %d", err);
    }

    err = esp_codec_dev_open(s_mic, &fs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "codec_dev_open failed: %d", err);
        return err;
    }

    ESP_LOGI(TAG, "mic open: %d ch x %d-bit @ %d Hz",
             MIC_CHANNELS, MIC_BITS, MIC_SAMPLE_HZ);
    return ESP_OK;
}

esp_err_t mic_read(int16_t *buffer, size_t bytes)
{
    if (!s_mic) return ESP_ERR_INVALID_STATE;
    return esp_codec_dev_read(s_mic, buffer, bytes);
}
