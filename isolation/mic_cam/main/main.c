/* Pair: mic + camera concurrent.
 *
 * Mic task streams at 32-bit stereo 16 kHz with +42 dB gain, reports
 * RMS/peak every ~200 ms. Camera task grabs an SVGA JPEG every ~500 ms
 * and reports its length. Runs for N_FRAMES then prints DONE.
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
#include "esp_camera.h"
#include "driver/ledc.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"

static const char *TAG = "iso_mc";

#define SR              16000
#define CH              2
#define BITS            32
#define GAIN_DB         42
#define FRAME_SAMPLES   256
#define N_FRAMES        12       /* ~6 s of capture */

/* OV5640 DVP pin map (Waveshare ESP32-S3-CAM-OV5640 V1.1). */
#define CAM_PIN_XCLK    38
#define CAM_PIN_SIOD     8
#define CAM_PIN_SIOC     7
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

static esp_codec_dev_handle_t s_mic;
static atomic_bool s_done = false;

static void mic_task(void *arg)
{
    const size_t bytes = FRAME_SAMPLES * CH * (BITS / 8);
    int32_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_DEFAULT);
    if (!buf) { ESP_LOGE(TAG, "mic malloc"); vTaskDelete(NULL); return; }
    double sumsq = 0; int32_t peak = 0; int accum = 0;
    const int report_every = SR / FRAME_SAMPLES / 5;   /* ~200 ms */

    while (!atomic_load(&s_done)) {
        esp_err_t err = esp_codec_dev_read(s_mic, buf, bytes);
        if (err != ESP_OK) { ESP_LOGE(TAG, "mic read 0x%x", err); break; }
        for (int i = 0; i < FRAME_SAMPLES * CH; i++) {
            int32_t s = buf[i];
            int32_t a = s < 0 ? -s : s;
            if (a > peak) peak = a;
            double n = (double)s / 2147483648.0;
            sumsq += n * n;
        }
        if (++accum >= report_every) {
            int total = FRAME_SAMPLES * CH * accum;
            double rms = sqrt(sumsq / total);
            double rms_db = rms > 0 ? 20.0 * log10(rms) : -120.0;
            double p = (double)peak / 2147483648.0;
            double pk_db = p > 0 ? 20.0 * log10(p) : -120.0;
            ESP_LOGI(TAG, "mic t=%lld rms=%+6.1f peak=%+6.1f", esp_timer_get_time(), rms_db, pk_db);
            accum = 0; sumsq = 0; peak = 0;
        }
    }
    ESP_LOGI(TAG, "mic task exit");
    vTaskDelete(NULL);
}

static void cam_task(void *arg)
{
    for (int n = 0; n < N_FRAMES; n++) {
        camera_fb_t *f = esp_camera_fb_get();
        if (!f) {
            ESP_LOGE(TAG, "cam fb_get NULL n=%d", n);
            continue;
        }
        ESP_LOGI(TAG, "cam t=%lld frame=%d w=%u h=%u len=%u",
                 esp_timer_get_time(), n,
                 (unsigned)f->width, (unsigned)f->height, (unsigned)f->len);
        esp_camera_fb_return(f);
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    atomic_store(&s_done, true);
    ESP_LOGI(TAG, "DONE");
    vTaskDelete(NULL);
}

void app_main(void)
{
    ESP_LOGI(TAG, "mic+camera pair test: starting");

    /* --- Mic bring-up --- */
    s_mic = bsp_audio_codec_microphone_init();
    if (!s_mic) { ESP_LOGE(TAG, "mic init NULL"); return; }
    esp_codec_dev_set_in_gain(s_mic, (float)GAIN_DB);
    esp_codec_dev_sample_info_t fs = { .bits_per_sample = BITS, .channel = CH, .sample_rate = SR };
    ESP_ERROR_CHECK(esp_codec_dev_open(s_mic, &fs));
    ESP_LOGI(TAG, "mic open: %d Hz %dch %d-bit gain=%d dB", SR, CH, BITS, GAIN_DB);

    /* --- Camera bring-up --- */
    camera_config_t cfg = {
        .pin_pwdn = -1, .pin_reset = -1,
        .pin_xclk = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD, .pin_sccb_scl = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7, .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5, .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3, .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1, .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC, .pin_href = CAM_PIN_HREF, .pin_pclk = CAM_PIN_PCLK,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_SVGA,
        .jpeg_quality = 12,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST,
    };
    ESP_ERROR_CHECK(esp_camera_init(&cfg));
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "sensor PID=0x%x", s->id.PID);
        if (s->set_vflip) s->set_vflip(s, 1);
        if (s->set_hmirror) s->set_hmirror(s, 1);
    }

    xTaskCreatePinnedToCore(mic_task, "mic", 8192, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(cam_task, "cam", 8192, NULL, 5, NULL, 1);
}
