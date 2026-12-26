find_package(ament_cmake_gtest REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

# MCU kodu bu kez Gazebo'suz: hal.h'nin karşılığını testin kendisi veriyor
list(TRANSFORM firmware_sources PREPEND ${PROJECT_SOURCE_DIR}/)
ament_add_gtest(test_firmware test_firmware.cc ${firmware_sources})
target_include_directories(test_firmware PRIVATE ${PROJECT_SOURCE_DIR}/firmware)
target_link_libraries(test_firmware halzebo::hal)

# Aynı kod Gazebo'da, Kasva'nın üstünde. Az önce derlenen libkasva_mcu.so kullanılsın
ament_add_pytest_test(test_kasva test_kasva.py
  TIMEOUT 180
  ENV GZ_PARTITION=kasva_halzebo_test GZ_IP=127.0.0.1
  APPEND_ENV GZ_SIM_SYSTEM_PLUGIN_PATH=${halzebo_DIR}/../../../lib
  APPEND_LIBRARY_DIRS ${PROJECT_BINARY_DIR})
