cmake_minimum_required(VERSION 3.16)
# halzebo bileşeni: Esp32Hal, run_app ve hal.hpp
list(APPEND EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../../../halzebo/esp32)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(tamr_esp32)
