# Thin IDF wrapper for the diag coordinator. Pulls in the host-testable
# proto component for parse/escape.

execute_process(
    COMMAND git -C ${CMAKE_SOURCE_DIR} rev-parse --short HEAD
    OUTPUT_VARIABLE SESAME_GIT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(NOT SESAME_GIT_SHA)
    set(SESAME_GIT_SHA "nogit")
endif()

idf_component_register(
    SRCS "diag.c" "diag_build.c"
    INCLUDE_DIRS "include"
    REQUIRES diag_proto esp_timer freertos
    PRIV_REQUIRES esp_driver_usb_serial_jtag
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE
    SESAME_BUILD_ID="${SESAME_GIT_SHA}"
    SESAME_FW_VERSION="0.1.0"
)
