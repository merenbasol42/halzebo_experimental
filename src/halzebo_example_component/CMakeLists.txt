cmake_minimum_required(VERSION 3.20)
project(halzebo_example_component C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(halzebo_arduino REQUIRED)
include(cmake/components.cmake)

# Kaynak olarak kurulur: komponentler, kullanan projenin sketch'iyle birlikte derlenir
install(DIRECTORY components DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  halzebo_add_sketch(${PROJECT_NAME}_reader test/reader DEVICES ${PROJECT_NAME}::components)
  ament_add_pytest_test(test_as5600 test/test_as5600.py
    TIMEOUT 60
    ENV GZ_PARTITION=${PROJECT_NAME}_test GZ_IP=127.0.0.1
        READER_APP=$<TARGET_FILE:${PROJECT_NAME}_reader>)
endif()

ament_export_dependencies(halzebo_arduino)
ament_package(CONFIG_EXTRAS cmake/components.cmake)
