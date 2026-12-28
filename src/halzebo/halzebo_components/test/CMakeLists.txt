find_package(ament_cmake_gtest REQUIRED)

# devices/motor.cpp: hazır motorla aynı dosya ve sınıf adını seçmiş bir kullanıcının komponenti
# LIBRARIES: MPU6050, bizim yazmadığımız bir kitaplıkla da denenir
halzebo_add_sketch(halzebo_test_bench bench
  LIBRARIES libraries/MPU6050_light
  DEVICES ${HALZEBO_COMPONENTS} devices/motor.cpp)

# Gazebo sunucusunu testin içinde, penceresiz ve çizimsiz çalıştırır
ament_add_gtest(test_components test_components.cc
  TIMEOUT 120
  ENV GZ_PARTITION=${PROJECT_NAME}_test GZ_IP=127.0.0.1)
target_link_libraries(test_components gz-sim8::gz-sim8)
target_compile_definitions(test_components PRIVATE
  TEST_SKETCH="$<TARGET_FILE:halzebo_test_bench>")
add_dependencies(test_components halzebo_test_bench)
