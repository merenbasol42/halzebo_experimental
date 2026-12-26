cmake_minimum_required(VERSION 3.20)
project(tamr_protocol C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

# C'dir ve hiçbir şeye bağlı değildir: MCU projesi aynı iki dosyayı doğrudan derleyebilir
add_library(tamr_protocol STATIC src/protocol.c)
target_compile_options(tamr_protocol PRIVATE -Wconversion -Wdouble-promotion -Wshadow)
set_target_properties(tamr_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(tamr_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(TARGETS tamr_protocol EXPORT tamr_protocol ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol tamr_protocol)
endif()

ament_export_targets(tamr_protocol NAMESPACE tamr_protocol::)
ament_package()
