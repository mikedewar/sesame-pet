cmake_minimum_required(VERSION 3.16)

# Pick up Wi-Fi credentials from the main firmware's sdkconfig.override
# (gitignored, keeps the PSK out of this test tree). If it's missing, the
# test still builds but Wi-Fi won't associate.
set(_override "${CMAKE_CURRENT_SOURCE_DIR}/../../firmware/sdkconfig.override")
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    if(EXISTS "${_override}")
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;${_override}")
    else()
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    endif()
endif()

# Pull in protocol_examples_common from the ESP-IDF examples tree.
list(APPEND EXTRA_COMPONENT_DIRS
    "$ENV{IDF_PATH}/examples/common_components/protocol_examples_common")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sesame_iso_battery_wifi)
