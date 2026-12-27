#include "drive.h"

#include <math.h>

namespace {

constexpr float kPi = 3.14159265f;

float clamp(float value, float low, float high) { return fminf(fmaxf(value, low), high); }

void measure(Drive::Wheel& wheel, int32_t ticks, float dt)
{
    // Fark uint32 ile alınır: sayaç başa sarabilir
    const auto delta =
        static_cast<int32_t>(static_cast<uint32_t>(ticks) - static_cast<uint32_t>(wheel.ticks));
    wheel.ticks = ticks;
    wheel.speed = static_cast<float>(delta) * (2.0f * kPi / TICKS_PER_REV) / dt;
}

}  // namespace

void Drive::begin(uint32_t now_us, int32_t left_ticks, int32_t right_ticks)
{
    *this = Drive();
    time_us_ = now_us;
    command_time_us_ = now_us;
    wheels_[LEFT].ticks = left_ticks;
    wheels_[RIGHT].ticks = right_ticks;
}

void Drive::command(uint32_t now_us, float linear, float angular)
{
    if (isfinite(linear) && isfinite(angular)) {
        command_ = {linear, angular};
        command_time_us_ = now_us;
    }
}

void Drive::update(uint32_t now_us, int32_t left_ticks, int32_t right_ticks, bool estop)
{
    const float dt = static_cast<float>(now_us - time_us_) * 1e-6f;
    if (dt <= 0.0f) {
        return;
    }
    time_us_ = now_us;
    measure(wheels_[LEFT], left_ticks, dt);
    measure(wheels_[RIGHT], right_ticks, dt);

    command_timeout_ = now_us - command_time_us_ > COMMAND_TIMEOUT_US;
    if (command_timeout_) {
        command_ = {};
        // Saat başa sarınca süre dolmamış görünmesin
        command_time_us_ = now_us - COMMAND_TIMEOUT_US - 1u;
    }
    estop_ = estop;
    if (estop_) {
        stop_immediately();
    } else {
        update_target(dt);
        drive(dt);
    }
}

/// Acil durdurma: denetleyiciye güvenmeden sürücülerin PWM'i kesilir, motorlar kendi zıt
/// EMK'larıyla frenler. Buton bırakılınca robot sıfırdan hızlanır.
void Drive::stop_immediately()
{
    command_ = {};
    target_ = {};
    for (Wheel& wheel : wheels_) {
        wheel.target = 0.0f;
        wheel.integral = 0.0f;
        wheel.duty = 0.0f;
    }
}

void Drive::update_target(float dt)
{
    // Sıfırdan uzaklaşırken hızlanma, yaklaşırken yavaşlama sınırı geçerli
    const float change = command_.linear - target_.linear;
    const bool braking = change * target_.linear < 0.0f;
    const float linear_step = (braking ? LINEAR_DECELERATION : LINEAR_ACCELERATION) * dt;
    const float angular_step = ANGULAR_ACCELERATION * dt;
    target_.linear += clamp(change, -linear_step, linear_step);
    target_.angular += clamp(command_.angular - target_.angular, -angular_step, angular_step);
}

void Drive::drive(float dt)
{
    const float turn = target_.angular * WHEEL_SEPARATION / 2.0f;
    float left = (target_.linear - turn) / WHEEL_RADIUS;
    float right = (target_.linear + turn) / WHEEL_RADIUS;
    // İkisini birlikte küçült: robot yavaşlar ama istenen yaydan çıkmaz
    const float fastest = fmaxf(fabsf(left), fabsf(right));
    if (fastest > MAX_WHEEL_SPEED) {
        left *= MAX_WHEEL_SPEED / fastest;
        right *= MAX_WHEEL_SPEED / fastest;
    }
    drive_wheel(wheels_[LEFT], left, dt);
    drive_wheel(wheels_[RIGHT], right, dt);
}

void Drive::drive_wheel(Wheel& wheel, float target, float dt)
{
    if (target == 0.0f && wheel.speed == 0.0f) {
        wheel.integral = 0.0f;
    }
    // İleri besleme motor modelinden gereken duty'yi hesaplar, PI kalan farkı kapatır
    const float acceleration = (target - wheel.target) / dt;
    const float feedforward = target / NO_LOAD_SPEED + ACCELERATION_GAIN * acceleration;
    wheel.target = target;
    const float error = target - wheel.speed;
    const float integral = wheel.integral + SPEED_KI * error * dt;
    const float duty = feedforward + SPEED_KP * error + integral;
    // Çıkış doymuşken integrali büyütme
    if (fabsf(duty) < 1.0f || fabsf(integral) < fabsf(wheel.integral)) {
        wheel.integral = integral;
    }
    wheel.duty = clamp(duty, -1.0f, 1.0f);
}
