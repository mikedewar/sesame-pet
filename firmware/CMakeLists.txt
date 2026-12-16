cmake_minimum_required(VERSION 3.5)

# sdkconfig.override is NOT checked in (contains the Wi-Fi PSK — see
# sdkconfig.override.example). Fed into Kconfig last so its values win over
# sdkconfig.defaults. If it doesn't exist yet, the build will fail with a
# clear "WIFI_SSID is empty" style error; copy the example and fill in creds.
set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.override")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sesame-pet)
