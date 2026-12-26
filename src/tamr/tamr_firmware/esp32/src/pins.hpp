/// @file pins.hpp
/// @brief robot.h'deki mantıksal numaraların ESP32-S3'teki GPIO'ları. Kablolama değişince
///        yalnızca burası değişir. Kullanılamayan GPIO'lar: halzebo/esp32_hal.hpp.

#pragma once

#include "halzebo/esp32_hal.hpp"
#include "robot.h"

namespace tamr {

static_assert(LEFT_PWM_CHANNEL == 0 && RIGHT_PWM_CHANNEL == 1, "pwm sırası");
static_assert(LEFT_DIR_PIN == 0 && RIGHT_DIR_PIN == 1 && ESTOP_PIN == 2, "gpio sırası");
static_assert(LEFT == 0 && RIGHT == 1, "encoders sırası");

inline constexpr halzebo::Esp32Pins kPins{
    .pwm = {4, 5},
    // Acil durdurma butonu normalde kapalıdır ve pini toprağa çeker; basınca ya da kablo
    // kopunca pin yükselir
    .gpio = {halzebo::output(6), halzebo::output(7), halzebo::input_pullup(8)},
    .encoders = {{15, 16}, {17, 18}},
};

}  // namespace tamr
