# halzebo_add_app(<ad> <kaynak>...)
#
# MCU uygulama kodunu, Halzebo eklentisinin yükleyebileceği lib<ad>.so olarak derler.
# hal.h'de bulunmayan bir donanım işlevi çağrılırsa hata çalışırken değil burada çıkar.
function(halzebo_add_app name)
  add_library(${name} SHARED ${ARGN} ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/halzebo_host.c)
  target_link_libraries(${name} PRIVATE halzebo::hal)
  target_link_options(${name} PRIVATE -Wl,--no-undefined)
  # MCU kodu gdb'de her zaman satır satır izlenebilsin
  target_compile_options(${name} PRIVATE -g)
  # Adlar .so içinde kalsın: iki uygulamanın aynı adlı işlevleri karışmasın
  set_target_properties(${name} PROPERTIES
    C_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden)
endfunction()
