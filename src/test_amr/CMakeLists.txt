cmake_minimum_required(VERSION 3.20)
project(test_amr C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(halzebo REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

# MCU kodu ayrıca, gömülü projelerde alışılmış daha sıkı uyarılarla derlenir
set_source_files_properties(firmware/gazebo_main.cpp firmware/protocol.c PROPERTIES
  COMPILE_OPTIONS "-Wconversion;-Wdouble-promotion;-Wshadow")

# Aynı MCU kodu burada Gazebo için, test/CMakeLists.txt içinde sahte HAL ile derlenir
halzebo_add_app(test_amr_mcu firmware/gazebo_main.cpp firmware/protocol.c)

add_executable(edge_bridge src/edge_bridge.cpp firmware/protocol.c)
target_include_directories(edge_bridge PRIVATE firmware)
target_link_libraries(edge_bridge PRIVATE
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} rclcpp::rclcpp tf2_ros::tf2_ros)

install(TARGETS test_amr_mcu LIBRARY DESTINATION lib)
install(TARGETS edge_bridge DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/teleop.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz urdf worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  add_subdirectory(test)
endif()

ament_package()
