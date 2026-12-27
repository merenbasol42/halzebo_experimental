# Paketin komponentleri ve istedikleri kitaplıklar. Kullanan proje yalnızca şunları yazar:
#
#     find_package(halzebo_example_component REQUIRED)
#     halzebo_add_sketch(${PROJECT_NAME} arm DEVICES halzebo_example_component::components)
#
# Bu dosya hem burada hem kullanan projede çalışır; bu yüzden ${PROJECT_NAME} yerine paketin adı yazılır.
find_package(angles REQUIRED)

if(NOT TARGET halzebo_example_component::components)
  add_library(halzebo_example_component::components INTERFACE IMPORTED)
  # Yeni komponentin dosyasını ve kitaplığını buraya ekleyin; kitaplık package.xml'de de yazmalı
  target_sources(halzebo_example_component::components INTERFACE
    "${CMAKE_CURRENT_LIST_DIR}/../components/as5600.cpp")
  target_link_libraries(halzebo_example_component::components INTERFACE angles::angles)
endif()
