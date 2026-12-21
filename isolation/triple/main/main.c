/* Triple: mic + speaker + camera concurrent.
 *
 * Mic at 32-bit stereo 16 kHz +42 dB gain, reports every ~200 ms with
 * play=0/1 tag ground-truthed from firmware. Speaker plays 3 beeps
 * (150 ms on, 200 ms off) at vol=30/amp=6000 shortly after boot while
 * the camera is also running. Camera captures N_FRAMES JPEGs over the
 * run. On DONE, all peripherals quiesce.
 *
 * Pass criteria (automatable):
 *   - mic Δ (play_peak_max - silent_floor) > 5 dB
 *   - ≥10 camera frames, all 800×600, len > 1 KB
 *   - all 3 BEEP start/end pairs emitted
 *   - no panic, PA ends low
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
#include "esp_io_expander.h"

static const char *TAG = "iso_3";

#define SR              16000
#define CH              2
#define BITS            32
#define GAIN_DB         42
#define TONE_HZ         1000
#define VOLUME          60
#define AMPLITUDE       15000
#define FRAME_SAMPLES   256
#define BEEP_MS         150
#define GAP_MS          200
#define BEEPS           3
#define N_FRAMES        16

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
static esp_codec_dev_handle_t s_spk;
static esp_io_expander_handle_t s_ioe;
static atomic_int  s_play = 0;
static atomic_bool s_done = false;

static void write_sine(int ms)
{
    const int fpc = 512;
    const size_t bytes = fpc * CH * (BITS / 8);
    int32_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_DEFAULT);
    if (!buf) return;
    static double phase = 0.0;
    const double step = 2.0 * M_PI * (double)TONE_HZ / (double)SR;
    int64_t t_end = esp_timer_get_time() + (int64_t)ms * 1000;
    while (esp_timer_get_time() < t_end) {
        for (int i = 0; i < fpc; i++) {
            int16_t s16 = (int16_t)(sin(phase) * (double)AMPLITUDE);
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

static void mic_task(void *arg)
{
    const size_t bytes = FRAME_SAMPLES * CH * (BITS / 8);
    int32_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_DEFAULT);
    if (!buf) { ESP_LOGE(TAG, "mic malloc"); vTaskDelete(NULL); return; }
    double sumsq = 0; int32_t peak = 0; int accum = 0;
    const int report_every = SR / FRAME_SAMPLES / 5;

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
            ESP_LOGI(TAG, "mic t=%lld rms=%+6.1f peak=%+6.1f play=%d",
                     esp_timer_get_time(), rms_db, pk_db, atomic_load(&s_play));
            accum = 0; sumsq = 0; peak = 0;
        }
    }
    ESP_LOGI(TAG, "mic task exit");
    vTaskDelete(NULL);
}

static void speaker_task(void *arg)
{
    /* Wait until mic has reported a few baseline samples and the
     * codec-init startup click has settled out of the DMA pipeline. */
    vTaskDelay(pdMS_TO_TICKS(3000));
    for (int b = 0; b < BEEPS; b++) {
        atomic_store(&s_play, 1);
        if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 1);
        /* NS4150B needs ~20ms after enable before it drives output. */
        vTaskDelay(pdMS_TO_TICKS(30));
        ESP_LOGI(TAG, "BEEP beep=%d start_us=%lld", b, esp_timer_get_time());
        write_sine(BEEP_MS);
        ESP_LOGI(TAG, "BEEP beep=%d end_us=%lld",   b, esp_timer_get_time());
        /* Keep play=1 for the DMA drain tail: the mic frame straddling
         * the transition still carries beep samples, so tag it honestly. */
        vTaskDelay(pdMS_TO_TICKS(200));
        atomic_store(&s_play, 0);
        /* Let the amp drain before we cut it — otherwise the tail of the
         * last beep is lost and we get a click as the stage powers down. */
        vTaskDelay(pdMS_TO_TICKS(50));
        if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);
        if (b + 1 < BEEPS) vTaskDelay(pdMS_TO_TICKS(GAP_MS));
    }
    ESP_LOGI(TAG, "speaker done");
    vTaskDelete(NULL);
}

static void cam_task(void *arg)
{
    for (int n = 0; n < N_FRAMES; n++) {
        camera_fb_t *f = esp_camera_fb_get();
        if (!f) { ESP_LOGE(TAG, "cam fb_get NULL n=%d", n); continue; }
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
    ESP_LOGI(TAG, "triple test: mic+spk+cam starting");

    ESP_ERROR_CHECK(bsp_io_expander_init());
    vTaskDelay(pdMS_TO_TICKS(100));
    s_ioe = bsp_get_io_expander_handle();
    if (s_ioe) esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);

    /* Mic opens first (BSP convention). */
    s_mic = bsp_audio_codec_microphone_init();
    if (!s_mic) { ESP_LOGE(TAG, "mic init NULL"); return; }
    esp_codec_dev_set_in_gain(s_mic, (float)GAIN_DB);
    esp_codec_dev_sample_info_t fs = { .bits_per_sample = BITS, .channel = CH, .sample_rate = SR };
    ESP_ERROR_CHECK(esp_codec_dev_open(s_mic, &fs));

    /* Speaker opens with matching format on the duplex channel. */
    s_spk = bsp_audio_codec_speaker_init();
    if (!s_spk) { ESP_LOGE(TAG, "spk init NULL"); return; }
    esp_codec_dev_set_out_vol(s_spk, VOLUME);
    esp_codec_dev_set_out_mute(s_spk, false);
    ESP_ERROR_CHECK(esp_codec_dev_open(s_spk, &fs));
    ESP_LOGI(TAG, "mic+spk open: %d Hz %dch %d-bit gain=%d vol=%d", SR, CH, BITS, GAIN_DB, VOLUME);

    /* Then camera. */
    camera_config_t cfg = {
        .pin_pwdn = -1, .pin_reset = -1,
        .pin_xclk = CAM_PIN_XCLK,
        /* SCCB pins MUST be -1 on this shared-I2C board; see
         * memory/esp32-camera-sccb-pins-trap.md. */
        .pin_sccb_sda = -1, .pin_sccb_scl = -1,
        .sccb_i2c_port = BSP_I2C_NUM,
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

    xTaskCreatePinnedToCore(mic_task,     "mic", 8192, NULL, 7,  NULL, 0);
    xTaskCreatePinnedToCore(speaker_task, "spk", 8192, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(cam_task,     "cam", 8192, NULL, 4,  NULL, 1);
}
