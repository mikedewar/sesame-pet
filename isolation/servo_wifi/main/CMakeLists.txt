idf_component_register(
    SRCS "main.c" "sequences.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_timer
        esp_wifi
        esp_netif
        esp_event
        esp_http_server
        nvs_flash
        protocol_examples_common
        waveshare__esp32_s3_cam_ovxxxx
        waveshare__custom_io_expander_ch32v003
        driver
)
