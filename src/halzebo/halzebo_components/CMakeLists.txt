cmake_minimum_required(VERSION 3.20)
project(halzebo_components C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(halzebo_arduino REQUIRED)
include(cmake/halzebo_components.cmake)

# Kaynak olarak kurulur: kartın pin tablosu sketch'in .so'sundadır, komponentler onunla derlenir
install(DIRECTORY components DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  add_subdirectory(test)
endif()

ament_export_dependencies(halzebo_arduino)
ament_package(CONFIG_EXTRAS cmake/halzebo_components.cmake)
