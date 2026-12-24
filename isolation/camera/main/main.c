#include <string.h>
#include <stdlib.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_camera.h"
#include "driver/ledc.h"

static const char *TAG = "iso_cam";

/* Waveshare ESP32-S3-CAM-OV5640 V1.1 DVP pin map (BSP). */
#define CAM_PIN_PWDN    -1
#define CAM_PIN_RESET   -1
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

void app_main(void)
{
    ESP_LOGI(TAG, "isolation camera test: starting");

    camera_config_t cfg = {
        .pin_pwdn       = CAM_PIN_PWDN,
        .pin_reset      = CAM_PIN_RESET,
        .pin_xclk       = CAM_PIN_XCLK,
        .pin_sccb_sda   = CAM_PIN_SIOD,
        .pin_sccb_scl   = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7, .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5, .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3, .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1, .pin_d0 = CAM_PIN_D0,
        .pin_vsync      = CAM_PIN_VSYNC,
        .pin_href       = CAM_PIN_HREF,
        .pin_pclk       = CAM_PIN_PCLK,

        .xclk_freq_hz   = 20000000,
        .ledc_timer     = LEDC_TIMER_0,
        .ledc_channel   = LEDC_CHANNEL_0,

        .pixel_format   = PIXFORMAT_JPEG,
        .frame_size     = FRAMESIZE_SVGA,
        .jpeg_quality   = 12,
        .fb_count       = 2,
        .fb_location    = CAMERA_FB_IN_PSRAM,
        .grab_mode      = CAMERA_GRAB_LATEST,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x", err);
        return;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "sensor PID=0x%x", s->id.PID);
        if (s->set_vflip) s->set_vflip(s, 1);
        if (s->set_hmirror) s->set_hmirror(s, 1);
    }

    /* Warm the sensor (AWB/AE converge) before grabbing a dump frame. */
    ESP_LOGI(TAG, "warming up for 3 s...");
    for (int i = 0; i < 6; i++) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) {
            ESP_LOGI(TAG, "warmup frame %d: len=%u", i, (unsigned)fb->len);
            esp_camera_fb_return(fb);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    /* Dump one JPEG as hex with explicit markers so the Pi can reconstruct it. */
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        ESP_LOGE(TAG, "dump: fb_get NULL");
        return;
    }
    printf("\n===JPEG_BEGIN len=%u===\n", (unsigned)fb->len);
    for (size_t i = 0; i < fb->len; i++) {
        printf("%02x", fb->buf[i]);
        if ((i & 63) == 63) putchar('\n');
    }
    printf("\n===JPEG_END===\n");
    esp_camera_fb_return(fb);

    /* Then keep going with periodic frame info so the sensor stays live. */
    int n = 0;
    while (1) {
        camera_fb_t *f = esp_camera_fb_get();
        if (f) {
            ESP_LOGI(TAG, "frame %d: %ux%u len=%u", n++, (unsigned)f->width, (unsigned)f->height, (unsigned)f->len);
            esp_camera_fb_return(f);
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
