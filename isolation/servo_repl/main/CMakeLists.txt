idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_i2c esp_driver_usb_serial_jtag waveshare__esp32_s3_cam_ovxxxx
)
