/// @file app.hpp
/// @brief MCU uygulaması: kolu 3 saniyede bir 0 ile 1 radyan arasında götürür, hedefteyken LED'i
///        yakar. Gazebo'da da gerçek kartta da bu dosya, değişmeden derlenir.

#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "halzebo/hal.hpp"

// Numaralar gazebo/halzebo.yaml ve esp32/src/main.cpp ile aynı olmalıdır
constexpr std::uint8_t kMotorPwm = 0;
constexpr std::uint8_t kMotorDir = 0;
constexpr std::uint8_t kLed = 1;
constexpr std::uint8_t kEncoder = 0;

constexpr float kRadiansPerTick = 2.0f * 3.14159265f / 4000.0f;
constexpr float kGain = 1.0f;  // rad başına PWM doluluğu

template <class Board>
class App {
public:
    explicit App(Board& board) : board_(board) {}

    /// Açılışta bir kez
    void init() { drive(0.0f); }

    /// 10 ms'de bir. İşini bitirip dönmelidir: içinde bekleme (delay) olmaz
    void step()
    {
        const float target = (board_.hal.time_us() / 3000000u) % 2u == 0u ? 0.0f : 1.0f;
        const float angle =
            static_cast<float>(board_.hal.encoder_ticks(kEncoder)) * kRadiansPerTick;

        drive(kGain * (target - angle));
        board_.hal.gpio_write(kLed, std::fabs(target - angle) < 0.02f);

        if (++steps_ % 50u == 0u) {
            char text[48];
            const int size = std::snprintf(text, sizeof(text), "hedef %.2f  aci %.2f rad\r\n",
                                           static_cast<double>(target), static_cast<double>(angle));
            board_.hal.serial_write(reinterpret_cast<const std::uint8_t*>(text),
                                    static_cast<std::size_t>(size));
        }
    }

private:
    /// `duty`: -1 (tam geri) .. 1 (tam ileri)
    void drive(float duty)
    {
        board_.hal.gpio_write(kMotorDir, duty >= 0.0f);
        board_.hal.pwm_write(kMotorPwm, std::fmin(std::fabs(duty), 1.0f));
    }

    Board& board_;
    std::uint32_t steps_ = 0;
};
