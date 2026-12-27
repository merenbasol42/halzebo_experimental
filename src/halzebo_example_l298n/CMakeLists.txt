cmake_minimum_required(VERSION 3.20)
project(halzebo_example_l298n C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(halzebo_arduino REQUIRED)
find_package(halzebo_components REQUIRED)

# lib<proje adı>.so olur; gazebo/halzebo.yaml'daki `app` bu addır
# DEVICES yalnızca simülasyonda derlenir, gerçek karta gitmez
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS} gazebo/l298n.cpp)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  halzebo_add_sketch(${PROJECT_NAME}_coast test/coast DEVICES ${HALZEBO_COMPONENTS} gazebo/l298n.cpp)
  ament_add_pytest_test(test_l298n test/test_l298n.py
    TIMEOUT 60
    ENV GZ_PARTITION=${PROJECT_NAME}_test GZ_IP=127.0.0.1
        COAST_APP=$<TARGET_FILE:${PROJECT_NAME}_coast>)
endif()

ament_package()
