idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_timer
        waveshare__esp32_s3_cam_ovxxxx
        waveshare__custom_io_expander_ch32v003
        driver
)
