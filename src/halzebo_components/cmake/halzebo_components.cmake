# Hazır komponentlerin kaynakları. Kendi komponentleriniz gibi DEVICES ile verilir:
#
#     find_package(halzebo_components REQUIRED)
#     halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS} gazebo/l298n.cpp)
#
# Hepsi derlenir; hangisinin karta takılacağını model dosyasındaki <component>'ler belirler.
set(HALZEBO_COMPONENTS "")
foreach(_halzebo_component button encoder led motor potentiometer servo switch ultrasonic)
  list(APPEND HALZEBO_COMPONENTS
    "${CMAKE_CURRENT_LIST_DIR}/../components/${_halzebo_component}.cpp")
endforeach()
unset(_halzebo_component)
