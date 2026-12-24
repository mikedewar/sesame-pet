# Two build targets share this component:
#   - production: main.c, pulls in every peripheral
#   - diag-only (CONFIG_SESAME_DIAG_ONLY): main_diag_only.c, pulls in just the
#     diag coordinator — a tiny image the Pi's QEMU can run end-to-end.
if(CONFIG_SESAME_DIAG_ONLY)
    set(srcs "main_diag_only.c")
    set(reqs nvs_flash freertos diag)
else()
    set(srcs "main.c" "wake_beep.c")
    if(CONFIG_SESAME_DIAG_ENABLE)
        list(APPEND srcs "diag_cmds.c")
    endif()
    set(reqs
        esp_wifi esp_netif esp_event esp_timer
        esp_http_server esp_http_client
        nvs_flash freertos driver
        espressif__esp_codec_dev
        espressif__esp32-camera
        espressif__esp-sr
        waveshare__esp32_s3_cam_ovxxxx
        protocol_examples_common
        diag audio_utils)
endif()

set(INCLUDE_DIRS ".")

idf_component_register(SRCS "${srcs}"
                       INCLUDE_DIRS ${INCLUDE_DIRS}
                       PRIV_REQUIRES ${reqs})
