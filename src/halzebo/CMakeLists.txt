cmake_minimum_required(VERSION 3.20)
project(halzebo C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# Kart kodunun ve komponentlerin gördüğü başlıklar
add_library(headers INTERFACE)
target_include_directories(headers INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(headers INTERFACE cxx_std_17)

# Eklentinin Gazebo'suz kısmı; testler de kullanır
add_library(halzebo-core STATIC src/App.cc src/Config.cc src/SerialPort.cc)
set_target_properties(halzebo-core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(halzebo-core PUBLIC src)
target_link_libraries(halzebo-core PUBLIC headers ${CMAKE_DL_LIBS} PRIVATE yaml-cpp::yaml-cpp)

add_library(halzebo-system SHARED src/System.cc)
target_link_libraries(halzebo-system PRIVATE
  halzebo-core
  gz-plugin2::register
  gz-sim8::gz-sim8
)

install(TARGETS halzebo-system LIBRARY DESTINATION lib)
install(TARGETS headers EXPORT halzebo)
install(DIRECTORY include/ DESTINATION include)

# `source install/setup.bash` sonrası Gazebo eklentiyi kendiliğinden bulsun.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/halzebo.dsv.in")

if(BUILD_TESTING)
  add_subdirectory(test)
endif()

ament_export_targets(halzebo NAMESPACE halzebo::)
# Komponentler Gazebo'ya da bağlanır
ament_export_dependencies(gz_sim_vendor gz-sim8)
ament_package()
