find_package(ament_cmake_gtest REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

# MCU kodu bu kez Gazebo'suz: HAL'in karşılığını testin kendisi veriyor
ament_add_gtest(test_firmware test_firmware.cc ${PROJECT_SOURCE_DIR}/firmware/protocol.c)
target_include_directories(test_firmware PRIVATE ${PROJECT_SOURCE_DIR}/firmware)
target_link_libraries(test_firmware halzebo::hal)

# Aynı kod Gazebo'da, robotun üstünde. Az önce derlenen libtest_amr_mcu.so kullanılsın
ament_add_pytest_test(test_simulation test_simulation.py
  TIMEOUT 180
  ENV GZ_PARTITION=test_amr GZ_IP=127.0.0.1
  APPEND_ENV GZ_SIM_SYSTEM_PLUGIN_PATH=${halzebo_DIR}/../../../lib
  APPEND_LIBRARY_DIRS ${PROJECT_BINARY_DIR})
