# halzebo_add_app(<ad> <kaynak>...)
#
# MCU uygulama kodunu, Halzebo eklentisinin yükleyebileceği lib<ad>.so olarak derler.
# Kaynaklardan biri HALZEBO_APP(<uygulama sınıfı>) içermelidir (halzebo/gazebo_hal.hpp).
function(halzebo_add_app name)
  add_library(${name} SHARED ${ARGN})
  target_link_libraries(${name} PRIVATE halzebo::hal gz-sim8::gz-sim8)
  target_link_options(${name} PRIVATE -Wl,--no-undefined)
  # MCU kodu gdb'de her zaman satır satır izlenebilsin
  target_compile_options(${name} PRIVATE -g)
  # Adlar .so içinde kalsın: iki uygulamanın aynı adlı işlevleri karışmasın
  set_target_properties(${name} PROPERTIES
    C_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden)
endfunction()
