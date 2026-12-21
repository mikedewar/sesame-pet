idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_i2s
        esp_codec_dev
        esp_timer
        waveshare__esp32_s3_cam_ovxxxx
        espressif__esp32-camera
        espressif__esp-sr
        driver
)
