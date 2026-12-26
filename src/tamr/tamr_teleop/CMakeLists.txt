cmake_minimum_required(VERSION 3.20)
project(tamr_teleop NONE)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/teleop.py DESTINATION lib/${PROJECT_NAME})

ament_package()
