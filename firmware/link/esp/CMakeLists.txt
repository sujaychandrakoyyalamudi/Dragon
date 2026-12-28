# Dragon Link firmware for the ESP32-S3, built with ESP-IDF v5.5. See ../README.md.
#
#   idf.py build                                     Dragon Link v1 board
#   idf.py -B build-xiao -DSDKCONFIG=build-xiao/sdkconfig \
#          -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.xiao" build    XIAO ESP32-S3
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON) # only the parts of ESP-IDF that main/ needs
project(dragon_link)
