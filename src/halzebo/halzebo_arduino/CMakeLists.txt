cmake_minimum_required(VERSION 3.20)
project(halzebo_arduino C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(halzebo REQUIRED)
include(cmake/halzebo_add_sketch.cmake)

# Kaynak olarak kurulur: her sketch kendi kopyasını derler, durumları karışmaz
install(DIRECTORY cmake core third_party DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

if(BUILD_TESTING)
  add_subdirectory(test)
endif()

ament_export_dependencies(halzebo)
ament_package(CONFIG_EXTRAS cmake/include_sketch.cmake)
