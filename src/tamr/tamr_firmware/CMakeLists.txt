cmake_minimum_required(VERSION 3.20)
project(tamr_firmware C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(halzebo REQUIRED)
find_package(tamr_protocol REQUIRED)

# Aynı MCU kodu burada Gazebo için, testte sahte HAL ile derlenir. Gömülü projelerde
# alışılmış daha sıkı uyarılar yalnızca bizim kaynaklarımıza uygulanır
halzebo_add_app(tamr_mcu firmware/gazebo_main.cpp)
target_link_libraries(tamr_mcu PRIVATE tamr_protocol::tamr_protocol)
target_compile_options(tamr_mcu PRIVATE -Wconversion -Wdouble-promotion -Wshadow)

install(TARGETS tamr_mcu LIBRARY DESTINATION lib)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_firmware test/test_firmware.cc)
  target_include_directories(test_firmware PRIVATE firmware)
  target_link_libraries(test_firmware halzebo::hal tamr_protocol::tamr_protocol)
endif()

ament_package()
