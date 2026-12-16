#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"

#include "bsp/esp-bsp.h"
#include "mic.h"

static const char *TAG = "sesame-pet";

#define CHUNK_FRAMES 512

static int16_t peak_abs(const int16_t *buf, size_t n)
{
    int16_t p = 0;
    for (size_t i = 0; i < n; i++) {
        int16_t v = buf[i] < 0 ? -buf[i] : buf[i];
        if (v > p) p = v;
    }
    return p;
}

static void mic_sanity_task(void *arg)
{
    const size_t samples_per_chunk = CHUNK_FRAMES * MIC_CHANNELS;
    const size_t bytes_per_chunk   = samples_per_chunk * sizeof(int16_t);

    int16_t *buf = heap_caps_malloc(bytes_per_chunk, MALLOC_CAP_SPIRAM);
    if (!buf) {
        ESP_LOGE(TAG, "SPIRAM alloc failed (%u bytes)", (unsigned)bytes_per_chunk);
        vTaskDelete(NULL);
        return;
    }

    uint32_t chunk = 0;
    while (1) {
        esp_err_t err = mic_read(buf, bytes_per_chunk);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "mic_read: %d", err);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        int16_t peak = peak_abs(buf, samples_per_chunk);
        if ((chunk++ & 0x1F) == 0) {
            ESP_LOGI(TAG, "chunk %lu  peak=%d", (unsigned long)chunk, peak);
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "sesame-pet: mic sanity firmware");

    bsp_io_expander_init();
    vTaskDelay(pdMS_TO_TICKS(100));

    if (mic_init() != ESP_OK) {
        ESP_LOGE(TAG, "mic_init failed; halting");
        return;
    }

    xTaskCreatePinnedToCore(mic_sanity_task, "mic", 4096, NULL, 5, NULL, 1);
}
