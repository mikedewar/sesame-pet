/*
 * ESP32-S3-CAM-OV5640 minimal JPEG MJPEG server using legacy esp32-camera driver.
 *
 * The esp_video (new) driver has an S3 LCD_CAM YUV422 byte-phase-slip bug that
 * produces green/magenta scanline bands. The esp32-camera (legacy) driver puts
 * the OV5640 in JPEG-on-sensor mode so the DMA transfer is byte-opaque — slip
 * cannot corrupt the stream.
 *
 * Preserves the external contract: http://<ip>:81/stream is a multipart MJPEG
 * stream consumed by ~/.diane/esp32-cam/serve.py (the pi-diane:8778 viewer).
 */
#include <string.h>
#include <sys/param.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "protocol_examples_common.h"
#include "esp_camera.h"
#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
#include "esp_camera_af.h"
#endif

static const char *TAG = "cam";

/* Waveshare ESP32-S3-CAM-OV5640 V1.1 DVP pin map (BSP). */
#define CAM_PIN_PWDN    -1
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK    38
#define CAM_PIN_SIOD     8      /* I2C SDA to sensor */
#define CAM_PIN_SIOC     7      /* I2C SCL to sensor */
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

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t init_camera(void)
{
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

        .xclk_freq_hz   = 20000000,           /* 20 MHz works on this board */
        .ledc_timer     = LEDC_TIMER_0,
        .ledc_channel   = LEDC_CHANNEL_0,

        .pixel_format   = PIXFORMAT_JPEG,
        .frame_size     = FRAMESIZE_SVGA,     /* 800x600 to match old stream */
        .jpeg_quality   = 12,                 /* 0-63, lower=better */
        .fb_count       = 2,                  /* double buffer for continuous */
        .fb_location    = CAMERA_FB_IN_PSRAM,
        .grab_mode      = CAMERA_GRAB_LATEST,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x", err);
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "sensor PID=0x%x", s->id.PID);
        if (s->set_vflip) s->set_vflip(s, 1);
        if (s->set_hmirror) s->set_hmirror(s, 1);
    }
    return ESP_OK;
}

#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
static esp_err_t init_autofocus(void)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s || !esp_camera_af_is_supported(s)) {
        ESP_LOGW(TAG, "AF not supported for this sensor");
        return ESP_ERR_NOT_SUPPORTED;
    }
    esp_camera_af_config_t afc = {
        .mode       = ESP_CAMERA_AF_MODE_AUTO,  /* sensor's internal continuous AF */
        .timeout_ms = 2000,
    };
    esp_err_t err = esp_camera_af_init(s, &afc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "af_init failed: 0x%x", err);
        return err;
    }
    ESP_LOGI(TAG, "AF initialised (continuous)");
    return ESP_OK;
}

static esp_err_t af_trigger_handler(httpd_req_t *req)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) { httpd_resp_send_500(req); return ESP_FAIL; }
    esp_err_t err = esp_camera_af_trigger(s);
    char body[64];
    int n = snprintf(body, sizeof(body), "{\"ok\":%s,\"err\":\"0x%x\"}\n",
                     err == ESP_OK ? "true" : "false", err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, body, n);
}

static esp_err_t af_status_handler(httpd_req_t *req)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) { httpd_resp_send_500(req); return ESP_FAIL; }
    esp_camera_af_status_t st = {0};
    esp_err_t err = esp_camera_af_get_status(s, &st);
    char body[128];
    int n = snprintf(body, sizeof(body),
                     "{\"ok\":%s,\"err\":\"0x%x\",\"raw\":%u,\"focused\":%s,\"busy\":%s}\n",
                     err == ESP_OK ? "true" : "false", err,
                     st.raw, st.focused ? "true" : "false",
                     st.busy ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, body, n);
}
#endif

static esp_err_t stream_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    char part_hdr[64];
    esp_err_t res = ESP_OK;

    while (res == ESP_OK) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGW(TAG, "fb_get failed");
            res = ESP_FAIL;
            break;
        }

        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            int hlen = snprintf(part_hdr, sizeof(part_hdr), STREAM_PART,
                                (unsigned)fb->len);
            res = httpd_resp_send_chunk(req, part_hdr, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        }
        esp_camera_fb_return(fb);
    }
    return res;
}

static esp_err_t capture_handler(httpd_req_t *req)
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    return res;
}

static esp_err_t index_handler(httpd_req_t *req)
{
    const char *page =
        "<!doctype html><html><body style='margin:0;background:#111;color:#eee;"
        "font-family:sans-serif;text-align:center'>"
        "<div style='padding:6px;font-size:12px;opacity:.7'>"
        "ESP32-S3-CAM-OV5640 &middot; 800x600 JPEG &middot; sensor-encoded</div>"
        "<img src='/stream' style='max-width:100%;max-height:92vh;'>"
        "</body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, page, strlen(page));
}

static void start_http_servers(void)
{
    /* Stream on port 81 (preserves the viewer's expected endpoint). */
    httpd_config_t stream_cfg = HTTPD_DEFAULT_CONFIG();
    stream_cfg.server_port = 81;
    stream_cfg.ctrl_port   = 32769;
    stream_cfg.max_uri_handlers = 4;
    stream_cfg.stack_size  = 8192;
    httpd_handle_t stream_httpd = NULL;
    if (httpd_start(&stream_httpd, &stream_cfg) == ESP_OK) {
        httpd_uri_t stream_uri = {
            .uri = "/stream", .method = HTTP_GET,
            .handler = stream_handler, .user_ctx = NULL,
        };
        httpd_register_uri_handler(stream_httpd, &stream_uri);
        ESP_LOGI(TAG, "stream server on :81/stream");
    }

    /* Index + capture on port 80. */
    httpd_config_t main_cfg = HTTPD_DEFAULT_CONFIG();
    main_cfg.max_uri_handlers = 8;
    httpd_handle_t main_httpd = NULL;
    if (httpd_start(&main_httpd, &main_cfg) == ESP_OK) {
        httpd_uri_t idx = {
            .uri = "/", .method = HTTP_GET,
            .handler = index_handler, .user_ctx = NULL,
        };
        httpd_uri_t cap = {
            .uri = "/capture", .method = HTTP_GET,
            .handler = capture_handler, .user_ctx = NULL,
        };
        httpd_uri_t capb = {
            .uri = "/api/capture_binary", .method = HTTP_GET,
            .handler = capture_handler, .user_ctx = NULL,
        };
        httpd_register_uri_handler(main_httpd, &idx);
        httpd_register_uri_handler(main_httpd, &cap);
        httpd_register_uri_handler(main_httpd, &capb);
#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
        httpd_uri_t af_t = {
            .uri = "/af", .method = HTTP_GET,
            .handler = af_trigger_handler, .user_ctx = NULL,
        };
        httpd_uri_t af_s = {
            .uri = "/af/status", .method = HTTP_GET,
            .handler = af_status_handler, .user_ctx = NULL,
        };
        httpd_register_uri_handler(main_httpd, &af_t);
        httpd_register_uri_handler(main_httpd, &af_s);
        ESP_LOGI(TAG, "main server on :80 (/, /capture, /api/capture_binary, /af, /af/status)");
#else
        ESP_LOGI(TAG, "main server on :80 (/, /capture, /api/capture_binary)");
#endif
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(example_connect());

    if (init_camera() != ESP_OK) {
        ESP_LOGE(TAG, "camera init failed, halting");
        return;
    }
#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
    (void)init_autofocus();  /* non-fatal: stream still works without AF */
#endif
    start_http_servers();
    ESP_LOGI(TAG, "ready");
}
