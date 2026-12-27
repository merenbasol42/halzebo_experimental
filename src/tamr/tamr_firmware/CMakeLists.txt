cmake_minimum_required(VERSION 3.20)
project(tamr_firmware C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(halzebo_arduino REQUIRED)
find_package(halzebo_components REQUIRED)
find_package(tamr_protocol REQUIRED)

# Aynı klasörü gerçek kart için PlatformIO derler (platformio.ini). DEVICES yalnızca simülasyondadır
halzebo_add_sketch(${PROJECT_NAME} tamr DEVICES ${HALZEBO_COMPONENTS} gazebo/mpu6050.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE tamr_protocol::tamr_protocol)
# ESP32'de double işlemi yavaştır, sessizce dönüşmesin
set_source_files_properties(tamr/drive.cpp PROPERTIES
  COMPILE_OPTIONS "-Wconversion;-Wdouble-promotion;-Wshadow")

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES gazebo/halzebo.yaml DESTINATION share/${PROJECT_NAME}/gazebo)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_drive test/test_drive.cc tamr/drive.cpp)
  target_include_directories(test_drive PRIVATE tamr)
endif()

ament_package()
