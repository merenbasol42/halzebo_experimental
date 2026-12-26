# ESP-IDF bileşeni. Kart projesinin CMakeLists.txt'i bir üstteki klasörü (halzebo/esp32)
# EXTRA_COMPONENT_DIRS'e ekler. colcon bunu derlemez.
idf_component_register(
  SRCS esp32_hal.cpp
  INCLUDE_DIRS include ../../include
  REQUIRES esp_driver_gpio esp_driver_pcnt
  PRIV_REQUIRES esp_driver_ledc esp_driver_usb_serial_jtag esp_timer)
