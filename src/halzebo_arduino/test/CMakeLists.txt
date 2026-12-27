find_package(ament_cmake_gtest REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

halzebo_add_sketch(halzebo_test_sketch bench LIBRARIES library)
halzebo_add_sketch(halzebo_test_cpp_sketch platformio/src LIBRARIES platformio/include)

halzebo_add_sketch(halzebo_test_i2c_sketch i2c DEVICES devices/devices.cpp)
halzebo_add_sketch(halzebo_test_i2c_clash platformio/src LIBRARIES platformio/include
  DEVICES devices/clash.cpp)
halzebo_add_sketch(halzebo_test_i2c_wrong platformio/src LIBRARIES platformio/include
  DEVICES devices/wrong.cpp)

halzebo_add_sketch(halzebo_test_component_sketch components DEVICES devices/pins.cpp)
halzebo_add_sketch(halzebo_test_faulty_component platformio/src LIBRARIES platformio/include
  DEVICES devices/faulty.cpp)

ament_add_gtest(test_core test_core.cc)
target_compile_definitions(test_core PRIVATE
  TEST_SKETCH="$<TARGET_FILE:halzebo_test_sketch>"
  TEST_CPP_SKETCH="$<TARGET_FILE:halzebo_test_cpp_sketch>")
add_dependencies(test_core halzebo_test_sketch halzebo_test_cpp_sketch)

ament_add_gtest(test_i2c test_i2c.cc)
target_compile_definitions(test_i2c PRIVATE
  TEST_SKETCH="$<TARGET_FILE:halzebo_test_i2c_sketch>"
  TEST_CLASH="$<TARGET_FILE:halzebo_test_i2c_clash>"
  TEST_WRONG="$<TARGET_FILE:halzebo_test_i2c_wrong>")
add_dependencies(test_i2c
  halzebo_test_i2c_sketch halzebo_test_i2c_clash halzebo_test_i2c_wrong)

ament_add_gtest(test_components test_components.cc)
target_include_directories(test_components PRIVATE ../core)
target_compile_definitions(test_components PRIVATE
  TEST_SKETCH="$<TARGET_FILE:halzebo_test_component_sketch>"
  TEST_FAULTY="$<TARGET_FILE:halzebo_test_faulty_component>")
add_dependencies(test_components halzebo_test_component_sketch halzebo_test_faulty_component)

foreach(test test_core test_i2c test_components)
  target_link_libraries(${test} halzebo::hal gz-sim8::gz-sim8 ${CMAKE_DL_LIBS})
endforeach()

ament_add_pytest_test(test_ino_to_cpp test_ino_to_cpp.py)
