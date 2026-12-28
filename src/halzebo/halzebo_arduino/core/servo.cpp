/// @file servo.cpp
/// @brief Servo kitaplığının Gazebo karşılığı: darbeleri kartın saati üretir (core.cpp).

#include "Servo.h"

#include "halzebo/component_port.hpp"

static uint8_t servo_count = 0;

Servo::Servo() : index_(servo_count++) {}

uint8_t Servo::attach(int pin, int min, int max)
{
    detach();
    pin_ = pin;
    min_us_ = min;
    max_us_ = max;
    send();
    return index_;
}

void Servo::detach()
{
    if (attached()) {
        halzebo::finish_pulses(static_cast<uint8_t>(pin_));
        pin_ = -1;
    }
}

void Servo::write(int value)
{
    writeMicroseconds(value < MIN_PULSE_WIDTH ? static_cast<int>(map(constrain(value, 0, 180), 0, 180, min_us_, max_us_))
                                              : value);
}

void Servo::writeMicroseconds(int us)
{
    pulse_us_ = constrain(us, min_us_, max_us_);
    send();
}

int Servo::read() const { return static_cast<int>(map(pulse_us_ + 1, min_us_, max_us_, 0, 180)); }

void Servo::send() const
{
    if (attached()) {
        halzebo::start_pulses(static_cast<uint8_t>(pin_), REFRESH_INTERVAL, pulse_us_, "Servo");
    }
}
