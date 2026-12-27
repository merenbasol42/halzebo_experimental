find_package(ament_cmake_gtest REQUIRED)

halzebo_add_app(halzebo_test_app test_app.cc)
halzebo_add_app(halzebo_test_sensor_app test_sensor_app.cc)
halzebo_add_app(halzebo_test_component_app test_component_app.cc)

ament_add_gtest(test_core test_core.cc)
target_link_libraries(test_core halzebo-core)
target_compile_definitions(test_core PRIVATE TEST_APP="$<TARGET_FILE:halzebo_test_app>")
add_dependencies(test_core halzebo_test_app)

# Gazebo sunucusunu testin içinde, penceresiz ve çizimsiz çalıştırır
ament_add_gtest(test_system test_system.cc
  TIMEOUT 120
  ENV GZ_PARTITION=halzebo_test GZ_IP=127.0.0.1
      GZ_SIM_SYSTEM_PLUGIN_PATH=${PROJECT_BINARY_DIR})
target_link_libraries(test_system halzebo-core gz-sim8::gz-sim8)
target_compile_definitions(test_system PRIVATE
  TEST_APP="$<TARGET_FILE:halzebo_test_app>"
  TEST_SENSOR_APP="$<TARGET_FILE:halzebo_test_sensor_app>"
  TEST_COMPONENT_APP="$<TARGET_FILE:halzebo_test_component_app>")
add_dependencies(test_system
  halzebo_test_app halzebo_test_sensor_app halzebo_test_component_app halzebo-system)
