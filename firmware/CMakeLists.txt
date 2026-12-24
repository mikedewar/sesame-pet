cmake_minimum_required(VERSION 3.5)

# Default overlay chain. `sdkconfig.override` carries the Wi-Fi PSK and is
# .gitignored. For non-Wi-Fi experiments (e.g. the mic sanity firmware) the
# builder can set SDKCONFIG_DEFAULTS on the command line to swap in a
# different overlay — see sdkconfig.mic_test.
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.override")
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.override")
    else()
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    endif()
endif()

list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/../components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sesame-pet)
