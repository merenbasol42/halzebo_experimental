find_package(ament_cmake_gtest REQUIRED)

# Kart kodunun yerine geçer; Arduino'lu gerçeği halzebo_arduino ve halzebo_components dener
add_library(halzebo_test_app SHARED test_app.cc)
target_link_libraries(halzebo_test_app PRIVATE headers)

ament_add_gtest(test_core test_core.cc)
target_link_libraries(test_core halzebo-core)

# Gazebo sunucusunu testin içinde, penceresiz ve çizimsiz çalıştırır
ament_add_gtest(test_system test_system.cc
  TIMEOUT 120
  ENV GZ_PARTITION=halzebo_test GZ_IP=127.0.0.1
      GZ_SIM_SYSTEM_PLUGIN_PATH=${PROJECT_BINARY_DIR})
target_link_libraries(test_system headers gz-sim8::gz-sim8)
add_dependencies(test_system halzebo-system)

foreach(test test_core test_system)
  target_compile_definitions(${test} PRIVATE TEST_APP="$<TARGET_FILE:halzebo_test_app>")
  add_dependencies(${test} halzebo_test_app)
endforeach()
