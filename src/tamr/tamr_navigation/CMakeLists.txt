cmake_minimum_required(VERSION 3.20)
project(tamr_navigation NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps DESTINATION share/${PROJECT_NAME})

ament_package()
