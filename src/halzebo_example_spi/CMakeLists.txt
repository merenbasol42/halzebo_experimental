cmake_minimum_required(VERSION 3.20)
project(halzebo_example_spi C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(halzebo_arduino REQUIRED)
find_package(halzebo_components REQUIRED)

# lib<proje adı>.so olur; gazebo/halzebo.yaml'daki `app` bu addır
# DEVICES yalnızca simülasyonda derlenir, gerçek karta gitmez
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS} gazebo/mcp3008.cpp)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_potentiometer test/test_potentiometer.py
    TIMEOUT 60
    ENV GZ_PARTITION=${PROJECT_NAME}_test GZ_IP=127.0.0.1)
endif()

ament_package()
