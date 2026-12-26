/// @file Motor.hh
/// @brief Motor sürücüsü, motor ve enkoder modeli. Gazebo'dan bağımsızdır, testler de kullanır.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace halzebo {

/// PWM+DIR sürücünün MCU'ya bağlı olduğu yerler
struct PwmDirPins {
    std::uint8_t pwm;  ///< PWM kanalı
    std::uint8_t dir;  ///< Yön pini: yüksekken eklem artı yönde döner
};

/// PWM+DIR sürücünün motora verdiği gerilimin pil gerilimine oranı (-1..1). PWM düşükken
/// sürücü motor uçlarını kısa devre eder; oran 0 iken motor bu yüzden frenler.
inline double pwm_dir_duty(double pwm, bool dir)
{
    pwm = std::clamp(pwm, 0.0, 1.0);
    return dir ? pwm : -pwm;
}

/// Redüktör çıkışındaki (tekerlekteki) değerler
struct MotorSpec {
    double stall_torque;   ///< Tam gerilimde, dururken verdiği tork (Nm)
    double no_load_speed;  ///< Tam gerilimde, yüksüz hızı (rad/s)
    double max_torque;     ///< Sürücünün akım sınırına karşılık gelen tork (Nm)
};

/// Fırçalı DC motorun doğrusal hız-tork eğrisi. Hızlandıkça zıt EMK torku azaltır;
/// duty 0 iken aynı terim motoru frenler.
inline double motor_torque(const MotorSpec& spec, double duty, double speed)
{
    // NaN de 0 sayılır: clamp onu geçirirdi, tek bir NaN fizik motorunu bozar
    duty = std::isfinite(duty) ? std::clamp(duty, -1.0, 1.0) : 0.0;
    const double torque = spec.stall_torque * (duty - speed / spec.no_load_speed);
    return std::clamp(torque, -spec.max_torque, spec.max_torque);
}

/// Eklem açısından (rad) toplam tik. Gerçek sayaç gibi int32 sınırında başa sarar.
inline std::int32_t encoder_ticks(double angle, double ticks_per_rev)
{
    const auto ticks = static_cast<std::int64_t>(std::floor(angle / (2.0 * M_PI) * ticks_per_rev));
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(ticks));
}

}  // namespace halzebo
