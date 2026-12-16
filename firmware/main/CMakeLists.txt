set(SOURCES
    "main.c"
    "mic_driver/mic.c"
)

set(INCLUDE_DIRS
    "."
    "mic_driver"
)

idf_component_register(
    SRCS ${SOURCES}
    INCLUDE_DIRS ${INCLUDE_DIRS}
)
