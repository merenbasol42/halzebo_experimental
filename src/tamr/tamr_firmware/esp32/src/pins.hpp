/// @file pins.hpp
/// @brief robot.h'deki mantıksal numaraların ESP32-S3'teki GPIO'ları. Kablolama değişince
///        yalnızca burası değişir.
///
/// N16R8'de kullanılamayanlar: 26-37 (flash ve PSRAM), 19-20 (USB), 43-44 (UART0);
/// 0, 3, 45 ve 46 açılış kipini seçer.

#pragma once

#include "driver/gpio.h"
#include "robot.h"

namespace tamr::pins {

static_assert(LEFT_PWM_CHANNEL == 0 && RIGHT_PWM_CHANNEL == 1, "kPwm sırası");
inline constexpr gpio_num_t kPwm[] = {GPIO_NUM_4, GPIO_NUM_5};

static_assert(LEFT_DIR_PIN == 0 && RIGHT_DIR_PIN == 1 && ESTOP_PIN == 2, "kGpio sırası");
inline constexpr gpio_num_t kGpio[] = {GPIO_NUM_6, GPIO_NUM_7, GPIO_NUM_8};

struct EncoderPins {
    gpio_num_t a;
    gpio_num_t b;
};
/// İleri giderken A, B'den önce yükselir.
static_assert(LEFT == 0 && RIGHT == 1, "kEncoder sırası");
inline constexpr EncoderPins kEncoder[] = {
    {GPIO_NUM_15, GPIO_NUM_16},
    {GPIO_NUM_17, GPIO_NUM_18},
};

}  // namespace tamr::pins
