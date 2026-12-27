find_package(ament_cmake_gtest REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

halzebo_add_sketch(halzebo_test_sketch bench LIBRARIES library)
halzebo_add_sketch(halzebo_test_cpp_sketch platformio/src LIBRARIES platformio/include)

ament_add_gtest(test_core test_core.cc)
target_link_libraries(test_core halzebo::hal ${CMAKE_DL_LIBS})
target_compile_definitions(test_core PRIVATE
  TEST_SKETCH="$<TARGET_FILE:halzebo_test_sketch>"
  TEST_CPP_SKETCH="$<TARGET_FILE:halzebo_test_cpp_sketch>")
add_dependencies(test_core halzebo_test_sketch halzebo_test_cpp_sketch)

ament_add_pytest_test(test_ino_to_cpp test_ino_to_cpp.py)
