cmake_minimum_required(VERSION 3.5)

# sdkconfig.override carries the Wi-Fi PSK, is .gitignored, and takes
# priority over sdkconfig.defaults.
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.override")
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.override")
    else()
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    endif()
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sensor-fw)
