/// @file motor.hpp
/// @brief PWM+DIR motor sürücüsü: işaretli duty'yi PWM kanalına ve yön pinine çevirir.

#pragma once

#include <cmath>
#include <cstdint>

#include "halzebo/hal.hpp"
#include "robot.h"

namespace test_amr {

struct MotorPins {
    std::uint8_t pwm;
    std::uint8_t dir;
};

static_assert(LEFT == 0 && RIGHT == 1, "kMotorPins sırası");
inline constexpr MotorPins kMotorPins[] = {
    {LEFT_PWM_CHANNEL, LEFT_DIR_PIN},
    {RIGHT_PWM_CHANNEL, RIGHT_DIR_PIN},
};

/// `motor`: LEFT ya da RIGHT. `duty`: -1 (tam geri) .. 1 (tam ileri); 0'da motor frenler.
template <class Derived>
void set_motor_duty(halzebo::Hal<Derived>& hal, std::uint8_t motor, float duty)
{
    hal.gpio_write(kMotorPins[motor].dir, duty >= 0.0f);
    hal.pwm_write(kMotorPins[motor].pwm, std::fabs(duty));
}

}  // namespace test_amr
