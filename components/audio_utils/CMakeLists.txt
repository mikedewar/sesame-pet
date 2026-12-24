# Component wrapper so the firmware can use the same audio_utils.c that the
# host tests compile under gcc. Zero ESP-IDF dependencies — this is pure C.
idf_component_register(
    SRCS "audio_utils.c"
    INCLUDE_DIRS "include"
)
