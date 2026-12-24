cmake_minimum_required(VERSION 3.8)
project(halzebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)

add_library(halzebo-system SHARED src/System.cc)
target_compile_features(halzebo-system PRIVATE cxx_std_17)
target_link_libraries(halzebo-system PRIVATE
  gz-plugin2::register
  gz-sim8::gz-sim8
)

install(TARGETS halzebo-system LIBRARY DESTINATION lib)

# `source install/setup.bash` sonrası Gazebo eklentiyi kendiliğinden bulsun.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/halzebo.dsv.in")

ament_package()
