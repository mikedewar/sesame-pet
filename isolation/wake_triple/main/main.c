/* Wake-triple: mic + speaker + camera concurrent, with wake-word → beep.
 *
 * All three peripherals open on the duplex codec + camera bus. The mic
 * feeds esp-sr (WakeNet "Hi ESP"), the speaker beeps on every detection,
 * and the camera captures JPEGs the whole time to prove the three paths
 * don't starve each other.
 *
 * Pass criteria (verify.py, reads serial):
 *   - AFE comes up: "AFE ready" and periodic "listen" lines with frames>0
 *   - ≥1 WAKE line within the capture window
 *   - every WAKE is followed by BEEP start/end pairs (BEEPS_PER_WAKE each)
 *   - ≥10 cam frames, all 800×600, every len > 1 KB
 *   - no panic
 *
 * Expect the operator to say "Hi ESP" at least once during the capture.
 */

#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_camera.h"
#include "driver/ledc.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_io_expander.h"

#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "model_path.h"

static const char *TAG = "iso_wt";

#define SR              16000
#define CH              2
#define BITS            32
#define GAIN_DB         42
#define VOLUME          80
#define AMPLITUDE       26000
#define BEEPS_PER_WAKE  3

/* "curious_v2" motif: rising C5 → F5 → A5 (C-major tonic/sub-dominant/sub-mediant).
 * Pitches and per-note timing lifted from robot_sounds_v2/curious_v2.wav. */
static const int s_beep_freqs[BEEPS_PER_WAKE]   = { 523, 698, 880 };
static const int s_beep_ms[BEEPS_PER_WAKE]      = { 180, 105, 180 };
static const int s_beep_gap_ms[BEEPS_PER_WAKE-1] = { 40, 25 };
#define N_FRAMES        240

/* AFE wants 16-bit input; RMNM = reference/mic/null/mic = 4 interleaved
 * int16 slots per sample. RAW_CHANNELS MUST match the number of letters
 * in INPUT_FORMAT or feed_task will overflow its own buffer and feed
 * garbage into AFE (wakenet silently never triggers). */
#define AFE_RAW_CHANNELS   4
#define AFE_INPUT_FORMAT   "RMNM"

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

static const esp_afe_sr_iface_t *s_afe = NULL;
static esp_afe_sr_data_t *s_afe_data = NULL;

static atomic_int  s_run      = 1;
static atomic_int  s_wake_cnt = 0;
static atomic_int  s_beep_cnt = 0;
static atomic_bool s_done     = false;

static QueueHandle_t s_beep_q;

#define SINE_FPC 512
static int32_t s_sine_buf[SINE_FPC * CH];

static void write_sine(int ms, int freq_hz)
{
    const size_t bytes = SINE_FPC * CH * sizeof(int32_t);
    static double phase = 0.0;
    const double step = 2.0 * M_PI * (double)freq_hz / (double)SR;
    int64_t t_end = esp_timer_get_time() + (int64_t)ms * 1000;
    while (esp_timer_get_time() < t_end) {
        for (int i = 0; i < SINE_FPC; i++) {
            int16_t s16 = (int16_t)(sin(phase) * (double)AMPLITUDE);
            int32_t s32 = ((int32_t)s16) << 16;
            s_sine_buf[i * CH + 0] = s32;
            s_sine_buf[i * CH + 1] = s32;
            phase += step;
            if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
        }
        esp_codec_dev_write(s_spk, s_sine_buf, bytes);
    }
}

static esp_err_t amp_set_with_retry(int level, const char *where, int wake)
{
    if (!s_ioe) {
        ESP_LOGW(TAG, "AMP %s level=%d wake=%d: ioe NULL", where, level, wake);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < 5; attempt++) {
        err = esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, level);
        if (err == ESP_OK) {
            if (attempt > 0) ESP_LOGW(TAG, "AMP %s level=%d wake=%d: ok after %d retries",
                                      where, level, wake, attempt);
            return err;
        }
        ESP_LOGE(TAG, "AMP %s level=%d wake=%d attempt=%d err=0x%x (%s)",
                 where, level, wake, attempt, err, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    ESP_LOGE(TAG, "AMP %s level=%d wake=%d: giving up after 5 attempts", where, level, wake);
    return err;
}

static void beep_task(void *arg)
{
    int ev;
    ESP_LOGI(TAG, "beep_task: entered, ready");
    while (atomic_load(&s_run)) {
        if (xQueueReceive(s_beep_q, &ev, pdMS_TO_TICKS(100)) != pdTRUE) continue;
        atomic_fetch_add(&s_beep_cnt, 1);
        amp_set_with_retry(1, "on", ev);
        /* NS4150B needs ~20ms after enable before it actually drives output
         * (soft-start / pop-suppression). Without this delay the first
         * ~30-50ms of each beep is swallowed, making short bursts sound
         * absent even though the codec is streaming the sine. */
        vTaskDelay(pdMS_TO_TICKS(30));
        for (int b = 0; b < BEEPS_PER_WAKE; b++) {
            ESP_LOGI(TAG, "BEEP wake=%d beep=%d hz=%d start_us=%lld",
                     ev, b, s_beep_freqs[b], esp_timer_get_time());
            write_sine(s_beep_ms[b], s_beep_freqs[b]);
            ESP_LOGI(TAG, "BEEP wake=%d beep=%d end_us=%lld",   ev, b, esp_timer_get_time());
            if (b + 1 < BEEPS_PER_WAKE) vTaskDelay(pdMS_TO_TICKS(s_beep_gap_ms[b]));
        }
        /* Let the amp drain before we cut it — otherwise the tail of the
         * last beep is lost and we get a click as the stage powers down. */
        vTaskDelay(pdMS_TO_TICKS(50));
        amp_set_with_retry(0, "off", ev);
    }
    vTaskDelete(NULL);
}

static void feed_task(void *arg)
{
    int chunk = s_afe->get_feed_chunksize(s_afe_data);
    int fch   = s_afe->get_feed_channel_num(s_afe_data);
    (void)fch;
    ESP_LOGI(TAG, "feed_task: chunk=%d fch=%d", chunk, fch);

    const size_t raw_bytes = (size_t)chunk * sizeof(int16_t) * AFE_RAW_CHANNELS;
    int16_t *i2s_buf = heap_caps_malloc(raw_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    const size_t dma_bytes = (size_t)chunk * sizeof(int32_t) * CH;
    int32_t *dma_buf = heap_caps_malloc(dma_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);

    if (!i2s_buf || !dma_buf) {
        ESP_LOGE(TAG, "feed_task alloc failed i2s=%p dma=%p", i2s_buf, dma_buf);
        vTaskDelete(NULL); return;
    }

    while (atomic_load(&s_run)) {
        esp_err_t err = esp_codec_dev_read(s_mic, dma_buf, dma_bytes);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "feed read 0x%x", err);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        for (int i = 0; i < chunk; i++) {
            int16_t L = (int16_t)(dma_buf[i * 2 + 0] >> 16);
            int16_t R = (int16_t)(dma_buf[i * 2 + 1] >> 16);
            i2s_buf[i * 4 + 0] = 0;
            i2s_buf[i * 4 + 1] = L;
            i2s_buf[i * 4 + 2] = 0;
            i2s_buf[i * 4 + 3] = R;
        }
        s_afe->feed(s_afe_data, i2s_buf);
    }
    free(i2s_buf); free(dma_buf);
    vTaskDelete(NULL);
}

static void fetch_task(void *arg)
{
    int64_t last_tick = esp_timer_get_time();
    int frames = 0;
    int vad_speech = 0;
    while (atomic_load(&s_run)) {
        afe_fetch_result_t *res = s_afe->fetch(s_afe_data);
        if (!res) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
        if (res->ret_value != ESP_OK) continue;
        frames++;
        if (res->vad_state == VAD_SPEECH) vad_speech++;
        if (res->wakeup_state == WAKENET_DETECTED) {
            int n = atomic_fetch_add(&s_wake_cnt, 1) + 1;
            ESP_LOGI(TAG, "WAKE t=%lld wake=%d", esp_timer_get_time(), n);
            xQueueSend(s_beep_q, &n, 0);
        }
        int64_t now = esp_timer_get_time();
        if (now - last_tick > 5000000) {
            ESP_LOGI(TAG, "listen t=%lld frames=%d vad_speech=%d wakes=%d beeps=%d",
                     now, frames, vad_speech,
                     atomic_load(&s_wake_cnt), atomic_load(&s_beep_cnt));
            last_tick = now;
            frames = 0;
            vad_speech = 0;
        }
    }
    vTaskDelete(NULL);
}

static void cam_task(void *arg)
{
    for (int n = 0; n < N_FRAMES && atomic_load(&s_run); n++) {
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
    ESP_LOGI(TAG, "wake_triple start (SR=%d BITS=%d CH=%d)", SR, BITS, CH);

    /* IOE comes up at boot. NOTE: once esp_camera_init() runs below,
     * esp_io_expander_set_level() starts returning ESP_ERR_INVALID_STATE,
     * which keeps the NS4150B amp muted. amp_set_with_retry logs this so
     * we can see it in the serial trace. Camera-vs-IOE interaction still
     * needs root-causing — it affects every camera-including test. */
    ESP_ERROR_CHECK(bsp_io_expander_init());
    vTaskDelay(pdMS_TO_TICKS(100));
    s_ioe = bsp_get_io_expander_handle();
    ESP_LOGI(TAG, "ioe handle=%p (pre-camera)", s_ioe);
    amp_set_with_retry(0, "boot", -1);

    /* Mic first, matching BSP convention and the other isolation tests. */
    s_mic = bsp_audio_codec_microphone_init();
    if (!s_mic) { ESP_LOGE(TAG, "mic init NULL"); return; }
    esp_codec_dev_set_in_gain(s_mic, (float)GAIN_DB);
    esp_codec_dev_sample_info_t fs = { .bits_per_sample = BITS, .channel = CH, .sample_rate = SR };
    ESP_ERROR_CHECK(esp_codec_dev_open(s_mic, &fs));

    s_spk = bsp_audio_codec_speaker_init();
    if (!s_spk) { ESP_LOGE(TAG, "spk init NULL"); return; }
    esp_codec_dev_set_out_vol(s_spk, VOLUME);
    esp_codec_dev_set_out_mute(s_spk, false);
    ESP_ERROR_CHECK(esp_codec_dev_open(s_spk, &fs));
    ESP_LOGI(TAG, "mic+spk open, gain=%d vol=%d", GAIN_DB, VOLUME);

    /* Camera up before AFE so any sensor-init glitches don't race the
     * wakenet startup window. */
    /* pin_sccb_sda/scl MUST be -1: setting real GPIO numbers makes
     * esp32-camera create a NEW I2C bus on port 1 bound to the same pads
     * as the BSP's port-0 bus, which zombifies every previously-issued
     * device handle (IOE, ES8311, ES7210) with ESP_ERR_INVALID_STATE on
     * next transfer. With pins=-1 the camera takes the SCCB_Use_Port
     * branch and shares the BSP's existing port-0 bus — see
     * https://github.com/espressif/esp32-camera/issues/434 */
    camera_config_t cfg = {
        .pin_pwdn = -1, .pin_reset = -1,
        .pin_xclk = CAM_PIN_XCLK,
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

    srmodel_list_t *models = esp_srmodel_init("model");
    if (!models) { ESP_LOGE(TAG, "esp_srmodel_init failed (model partition empty?)"); return; }
    char *wn = esp_srmodel_filter(models, ESP_WN_PREFIX, NULL);
    ESP_LOGI(TAG, "wakenet model: %s", wn ? wn : "(none)");
    if (!wn) { ESP_LOGE(TAG, "no wakenet model; aborting"); return; }

    afe_config_t *afe_cfg = afe_config_init(AFE_INPUT_FORMAT, models, AFE_TYPE_SR, AFE_MODE_LOW_COST);
    if (!afe_cfg) { ESP_LOGE(TAG, "afe_config_init failed"); return; }
    /* afe_config_init picks mode 4 (DET_MODE_3CH_90) by default, but that
     * assumes a 3-mic front-end; our RMNM pipeline post-BSS is single-channel
     * into wakenet. Force aggressive single-channel mode or wn9_hiesp never
     * triggers. */
    afe_cfg->wakenet_mode = DET_MODE_95;
    ESP_LOGI(TAG, "wakenet_mode forced to DET_MODE_95 (single-channel aggressive)");
    s_afe = esp_afe_handle_from_config(afe_cfg);
    s_afe_data = s_afe->create_from_config(afe_cfg);
    afe_config_free(afe_cfg);
    if (!s_afe_data) { ESP_LOGE(TAG, "afe create_from_config failed"); return; }
    ESP_LOGI(TAG, "AFE ready; listening for wakeword");

    s_beep_q = xQueueCreate(4, sizeof(int));

    xTaskCreatePinnedToCore(beep_task,  "beep",  8192, NULL, 6,  NULL, 0);
    xTaskCreatePinnedToCore(feed_task,  "feed",  8192, NULL, 5,  NULL, 0);
    xTaskCreatePinnedToCore(fetch_task, "fetch", 8192, NULL, 5,  NULL, 1);
    xTaskCreatePinnedToCore(cam_task,   "cam",   8192, NULL, 4,  NULL, 1);

    /* Boot self-test: fire one fake wake 1 s in so we can prove the speaker
     * path works end-to-end before anyone tries to say "Hi ESP". If the
     * motif plays here but not after a real wake, the detector is the bug;
     * if no sound at all, amp/codec is the bug. */
    vTaskDelay(pdMS_TO_TICKS(1000));
    int bootwake = 0;
    xQueueSend(s_beep_q, &bootwake, 0);
    ESP_LOGI(TAG, "BOOT self-test: queued fake wake=0");
}
