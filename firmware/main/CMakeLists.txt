

set(srcs "main.c"
)
set(INCLUDE_DIRS 
    "."
)

idf_component_register(SRCS "${srcs}"
                       INCLUDE_DIRS ${INCLUDE_DIRS}
                       PRIV_REQUIRES
                           esp_wifi esp_netif esp_event esp_timer
                           esp_http_server esp_http_client
                           nvs_flash freertos driver
                           espressif__esp_codec_dev
                           espressif__esp32-camera
                           espressif__esp-sr
                           waveshare__esp32_s3_cam_ovxxxx
                           protocol_examples_common)
