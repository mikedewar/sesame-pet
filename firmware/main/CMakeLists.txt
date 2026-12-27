set(srcs "main.c" "sequences.c")

set(reqs
    esp_wifi esp_netif esp_event esp_timer
    esp_http_server esp_app_format
    nvs_flash freertos driver
    espressif__esp_codec_dev espressif__esp_io_expander
    espressif__esp32-camera
    waveshare__esp32_s3_cam_ovxxxx
    protocol_examples_common)

idf_component_register(SRCS "${srcs}"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES ${reqs})
