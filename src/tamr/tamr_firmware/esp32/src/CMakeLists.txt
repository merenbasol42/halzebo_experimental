set(PROTOCOL ${CMAKE_CURRENT_LIST_DIR}/../../../tamr_protocol)

# Kartın girişini derleme ortamı seçer (platformio.ini)
if(TAMR_BENCH)
  set(MAIN bench_main.cpp bench_robot.cpp)
else()
  set(MAIN main.cpp)
endif()

idf_component_register(
  SRCS ${MAIN} ${PROTOCOL}/src/protocol.c
  INCLUDE_DIRS . ../../firmware ${PROTOCOL}/include
  REQUIRES halzebo esp_driver_gptimer esp_driver_usb_serial_jtag)
