cmake_minimum_required(VERSION 3.16)

set(_override "${CMAKE_CURRENT_SOURCE_DIR}/../../firmware/sdkconfig.override")
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    if(EXISTS "${_override}")
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;${_override}")
    else()
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    endif()
endif()

list(APPEND EXTRA_COMPONENT_DIRS
    "$ENV{IDF_PATH}/examples/common_components/protocol_examples_common")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sesame_servo_one)
