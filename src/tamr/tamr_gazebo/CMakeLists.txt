cmake_minimum_required(VERSION 3.20)
project(tamr_gazebo NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # Gazebo testin içinde, penceresiz ve çizimsiz çalışır
  ament_add_pytest_test(test_simulation test/test_simulation.py
    TIMEOUT 180
    ENV GZ_PARTITION=tamr_test GZ_IP=127.0.0.1)
endif()

ament_package()
