cmake_minimum_required(VERSION 3.20)
project(tamr_base C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tamr_protocol REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

add_executable(base_driver src/base_driver.cpp src/serial_port.cpp)
target_link_libraries(base_driver PRIVATE
  diagnostic_updater::diagnostic_updater ${geometry_msgs_TARGETS} rclcpp::rclcpp
  ${sensor_msgs_TARGETS} tamr_protocol::tamr_protocol)

add_executable(odometry src/odometry_node.cpp)
target_link_libraries(odometry PRIVATE
  ${geometry_msgs_TARGETS} message_filters::message_filters ${nav_msgs_TARGETS}
  rclcpp::rclcpp ${sensor_msgs_TARGETS} tf2_ros::tf2_ros)

install(TARGETS base_driver odometry DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_odometry test/test_odometry.cpp)
  ament_add_gtest(test_mcu_state test/test_mcu_state.cpp)
  # Düğümleri, MCU'nun yerine geçen sanal bir terminalle çalıştırır
  ament_add_pytest_test(test_nodes test/test_nodes.py
    TIMEOUT 60
    ENV BASE_DRIVER=$<TARGET_FILE:base_driver> ODOMETRY=$<TARGET_FILE:odometry>
        ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
endif()

ament_package()
