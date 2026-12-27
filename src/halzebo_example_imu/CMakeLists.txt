cmake_minimum_required(VERSION 3.20)
project(halzebo_example_imu C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(halzebo_arduino REQUIRED)
find_package(halzebo_components REQUIRED)

# LIBRARIES gerçek kartta da kullanılır, DEVICES yalnızca simülasyondadır
halzebo_add_sketch(${PROJECT_NAME} turntable
  LIBRARIES libraries/MPU6050_light
  DEVICES ${HALZEBO_COMPONENTS} gazebo/mpu6050.cpp)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_turntable test/test_turntable.py
    TIMEOUT 60
    ENV GZ_PARTITION=${PROJECT_NAME}_test GZ_IP=127.0.0.1)
endif()

ament_package()
