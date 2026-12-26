set(SOURCE_ROOT ${CMAKE_CURRENT_LIST_DIR}/../../../..)

# Kartın girişini derleme ortamı seçer (platformio.ini)
if(TAMR_BENCH)
  set(MAIN bench_main.cpp bench_robot.cpp)
else()
  set(MAIN main.cpp)
endif()

idf_component_register(
  SRCS ${MAIN} esp_hal.cpp ${SOURCE_ROOT}/tamr/tamr_protocol/src/protocol.c
  INCLUDE_DIRS
    .
    ../../firmware
    ${SOURCE_ROOT}/halzebo/include
    ${SOURCE_ROOT}/tamr/tamr_protocol/include
  REQUIRES
    esp_driver_gpio esp_driver_gptimer esp_driver_ledc esp_driver_pcnt
    esp_driver_usb_serial_jtag esp_timer)
