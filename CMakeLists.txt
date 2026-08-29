cmake_minimum_required(VERSION 3.16)

# This is a single-board project. Pin the target so a fresh checkout cannot
# accidentally configure itself as an ESP32 (the ESP-IDF default target).
set(IDF_TARGET "esp32s3" CACHE STRING "ESP-IDF target" FORCE)
set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(fridge_inside_board)
