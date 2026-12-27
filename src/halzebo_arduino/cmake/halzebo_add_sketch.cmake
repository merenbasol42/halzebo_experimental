# halzebo_add_sketch(<ad> <sketch klasörü> [LIBRARIES <kitaplık klasörü>...]
#                    [DEVICES <kaynak ya da hedef>...])
#
# Arduino sketch'ini, Halzebo eklentisinin yükleyebileceği lib<ad>.so olarak derler. Klasör iki
# türlü olabilir:
#   - Arduino IDE sketch'i: klasörün içindeki .ino, .cpp ve .c dosyaları derlenir. Klasörle aynı
#     adlı .ino ana dosyadır.
#   - .ino'suz klasör, örneğin bir PlatformIO projesinin src/'si: alt klasörlerdekiler dahil
#     bütün .cpp ve .c dosyaları derlenir. setup() ve loop() bunların birindedir.
#
# LIBRARIES: indirilmiş Arduino kitaplıklarının klasörleri; kaynakları src/ altında ya da
# doğrudan klasörün içinde olabilir.
#
# DEVICES: karta takılı komponentlerin simüle karşılıkları, halzebo/component.hpp ile yazılır.
# Gazebo'ya bağlanırlar; sketch'in klasörünün dışında tutun ki gerçek kart için derlenmesinler.
# Başka bir paketin komponentleri CMake hedefi olarak verilir (halzebo_example_component::components);
# hedef, kaynakların yanında onların istediği kitaplıkları da taşır.
set(_halzebo_arduino_dir "${CMAKE_CURRENT_LIST_DIR}/..")

function(halzebo_add_sketch name folder)
  cmake_parse_arguments(ARG "" "" "LIBRARIES;DEVICES" ${ARGN})
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  get_filename_component(dir "${_halzebo_arduino_dir}" REALPATH)
  set(api "${dir}/third_party/ArduinoCore-API")
  get_filename_component(folder "${folder}" ABSOLUTE)

  file(GLOB sketches CONFIGURE_DEPENDS "${folder}/*.ino")
  if(sketches)
    get_filename_component(main "${folder}" NAME)
    set(main "${folder}/${main}.ino")
    if(NOT main IN_LIST sketches)
      message(FATAL_ERROR "halzebo_add_sketch: ${main} yok; ana .ino'nun adı klasörünkiyle aynı olmalı")
    endif()
    list(REMOVE_ITEM sketches "${main}")
    set(generated "${CMAKE_CURRENT_BINARY_DIR}/${name}.ino.cpp")
    add_custom_command(OUTPUT "${generated}"
      COMMAND Python3::Interpreter "${dir}/cmake/ino_to_cpp.py" "${generated}" "${main}" ${sketches}
      DEPENDS "${dir}/cmake/ino_to_cpp.py" "${main}" ${sketches}
      COMMENT "${name}: .ino dosyaları C++'a çevriliyor" VERBATIM)
    file(GLOB sources CONFIGURE_DEPENDS "${folder}/*.cpp" "${folder}/*.c")
    list(APPEND sources "${generated}")
  else()
    file(GLOB_RECURSE sources CONFIGURE_DEPENDS "${folder}/*.cpp" "${folder}/*.c")
    if(NOT sources)
      message(FATAL_ERROR "halzebo_add_sketch: ${folder} içinde .ino, .cpp ya da .c dosyası yok")
    endif()
  endif()

  # Başkasının kodu: uyarıları bizim düzeltebileceğimiz şeyler değildir
  set(foreign "${api}/api/Common.cpp" "${api}/api/IPAddress.cpp" "${api}/api/Print.cpp"
              "${api}/api/Stream.cpp" "${api}/api/String.cpp")
  set(library_dirs "")
  foreach(library IN LISTS ARG_LIBRARIES)
    get_filename_component(library "${library}" ABSOLUTE)
    if(IS_DIRECTORY "${library}/src")
      set(library "${library}/src")
      file(GLOB_RECURSE files CONFIGURE_DEPENDS "${library}/*.cpp" "${library}/*.c")
    elseif(IS_DIRECTORY "${library}")
      file(GLOB files CONFIGURE_DEPENDS "${library}/*.cpp" "${library}/*.c")
    else()
      message(FATAL_ERROR "halzebo_add_sketch: kitaplık klasörü yok: ${library}")
    endif()
    list(APPEND foreign ${files})
    list(APPEND library_dirs "${library}")
  endforeach()
  set_source_files_properties(${foreign} PROPERTIES COMPILE_OPTIONS "-w")
  set_source_files_properties(${api}/api/Common.cpp ${api}/api/IPAddress.cpp ${api}/api/Print.cpp
    ${api}/api/Stream.cpp ${api}/api/String.cpp PROPERTIES COMPILE_DEFINITIONS HOST)

  set(device_sources "")
  set(device_targets "")
  foreach(device IN LISTS ARG_DEVICES)
    if(TARGET "${device}")
      list(APPEND device_targets "${device}")
    elseif(device MATCHES "^(.+)::")
      message(FATAL_ERROR "halzebo_add_sketch: ${device} yok; önce find_package(${CMAKE_MATCH_1} REQUIRED) yazın")
    else()
      list(APPEND device_sources "${device}")
    endif()
  endforeach()

  add_library(${name} SHARED ${sources} ${device_sources} "${dir}/core/core.cpp" "${dir}/core/board.cpp"
    "${dir}/core/servo.cpp" "${dir}/core/spi.cpp" "${dir}/core/wire.cpp" ${foreign})
  target_include_directories(${name} PRIVATE "${dir}/core" "${folder}")
  target_include_directories(${name} SYSTEM PRIVATE
    "${api}" "${api}/api/deprecated" "${api}/api/deprecated-avr-comp" ${library_dirs})
  target_link_libraries(${name} PRIVATE halzebo::headers)
  if(ARG_DEVICES)
    target_link_libraries(${name} PRIVATE gz-sim8::gz-sim8 ${device_targets})
  endif()
  target_compile_definitions(${name} PRIVATE ARDUINO=10819 ARDUINO_ARCH_GAZEBO)
  # Karşılığı olmayan bir Arduino işlevi, simülasyon açılırken değil derlenirken belli olsun
  target_link_options(${name} PRIVATE -Wl,--no-undefined)
  target_compile_options(${name} PRIVATE -g)
  # Gazebo başlıklarının GCC'ye özgü tekil (unique) simgeleri .so'yu bellekte sabitler; dünya
  # sıfırlanınca kod kapanıp yeniden yüklenebilmeli
  target_compile_options(${name} PRIVATE $<$<CXX_COMPILER_ID:GNU>:-fno-gnu-unique>)
  # Adlar .so içinde kalsın: iki uygulamanın aynı adlı işlevleri karışmasın
  set_target_properties(${name} PROPERTIES
    C_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden)
endfunction()
