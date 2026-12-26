/// @file app.hpp
/// @brief Test AMR'sinin sürüş yazılımı: hız komutunu tekerlek hızlarına çevirir, iki tekeri
///        PI ile sürer, enkoderlerden odometri üretir.
///
/// Gerçek MCU'da da bu dosya, değişmeden derlenir; donanıma yalnızca Board ile erişir (hal.hpp).

#pragma once

#include <cmath>
#include <cstdint>

#include "motor.hpp"
#include "protocol.h"
#include "robot.h"

namespace test_amr {

template <class Board>
class App {
public:
    explicit App(Board& board) : board_(board) {}

    void init()
    {
        state_ = State{};
        state_.time_us = board_.hal.time_us();
        state_.odometry_time_us = state_.time_us;
        state_.command_time_us = state_.time_us;
        state_.wheels[LEFT].ticks = board_.hal.encoder_ticks(LEFT);
        state_.wheels[RIGHT].ticks = board_.hal.encoder_ticks(RIGHT);
        set_motor_duty(board_.hal, LEFT, 0.0f);
        set_motor_duty(board_.hal, RIGHT, 0.0f);
    }

    void step()
    {
        const std::uint32_t now = board_.hal.time_us();
        const float dt = static_cast<float>(now - state_.time_us) * 1e-6f;
        state_.time_us = now;
        if (dt <= 0.0f) {
            return;  // açılıştaki ilk adım: hız henüz hesaplanamaz
        }

        receive_commands();
        const float left_angle = measure_wheel(LEFT, dt);
        const float right_angle = measure_wheel(RIGHT, dt);
        update_odometry(left_angle, right_angle);
        update_target(dt);
        drive(dt);

        if (now - state_.odometry_time_us >= ODOMETRY_PERIOD_US) {
            state_.odometry_time_us = now;
            send_odometry();
        }
    }

private:
    struct Wheel {
        std::int32_t ticks;
        float speed;     // ölçülen, rad/s
        float target;    // istenen, rad/s
        float integral;  // duty
    };

    struct State {
        std::uint32_t time_us;
        std::uint32_t odometry_time_us;
        std::uint32_t command_time_us;
        frame_parser_t parser;
        velocity_message_t command;  // Edge'in son istediği
        velocity_message_t target;   // ivme sınırlarıyla ona yaklaşan hedef
        Wheel wheels[2];
        float x, y, yaw;
    };

    static constexpr float kPi = 3.14159265f;

    static float clamp(float value, float low, float high)
    {
        return std::fmin(std::fmax(value, low), high);
    }

    void receive_commands()
    {
        std::uint8_t byte;
        while (board_.hal.serial_read(&byte, 1) == 1) {
            velocity_message_t message;
            if (frame_push(&state_.parser, byte) &&
                frame_read(&state_.parser, MESSAGE_VELOCITY, &message, sizeof(message)) &&
                std::isfinite(message.linear) && std::isfinite(message.angular)) {
                state_.command = message;
                state_.command_time_us = state_.time_us;
            }
        }
        if (state_.time_us - state_.command_time_us > COMMAND_TIMEOUT_US) {
            state_.command = {};
            // Saat başa sarınca süre dolmamış görünmesin
            state_.command_time_us = state_.time_us - COMMAND_TIMEOUT_US - 1u;
        }
    }

    /// Tekerleğin son çağrıdan beri döndüğü açı; hızını da günceller.
    float measure_wheel(std::uint8_t id, float dt)
    {
        Wheel& wheel = state_.wheels[id];
        const std::int32_t ticks = board_.hal.encoder_ticks(id);
        const auto delta = static_cast<std::int32_t>(
            static_cast<std::uint32_t>(ticks) - static_cast<std::uint32_t>(wheel.ticks));
        wheel.ticks = ticks;
        const float angle = static_cast<float>(delta) * (2.0f * kPi / TICKS_PER_REV);
        wheel.speed = angle / dt;
        return angle;
    }

    void drive_wheel(std::uint8_t id, float target, float dt)
    {
        Wheel& wheel = state_.wheels[id];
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
        if (std::fabs(duty) < 1.0f || std::fabs(integral) < std::fabs(wheel.integral)) {
            wheel.integral = integral;
        }
        set_motor_duty(board_.hal, id, clamp(duty, -1.0f, 1.0f));
    }

    void update_target(float dt)
    {
        // Sıfırdan uzaklaşırken hızlanma, yaklaşırken yavaşlama sınırı geçerli
        const float current = state_.target.linear;
        const float change = state_.command.linear - current;
        const bool braking = change * current < 0.0f;
        const float linear_step = (braking ? LINEAR_DECELERATION : LINEAR_ACCELERATION) * dt;
        const float angular_step = ANGULAR_ACCELERATION * dt;
        state_.target.linear += clamp(change, -linear_step, linear_step);
        state_.target.angular +=
            clamp(state_.command.angular - state_.target.angular, -angular_step, angular_step);
    }

    void drive(float dt)
    {
        const float turn = state_.target.angular * WHEEL_SEPARATION / 2.0f;
        float left = (state_.target.linear - turn) / WHEEL_RADIUS;
        float right = (state_.target.linear + turn) / WHEEL_RADIUS;
        // İkisini birlikte küçült: robot yavaşlar ama istenen yaydan çıkmaz
        const float fastest = std::fmax(std::fabs(left), std::fabs(right));
        if (fastest > MAX_WHEEL_SPEED) {
            left *= MAX_WHEEL_SPEED / fastest;
            right *= MAX_WHEEL_SPEED / fastest;
        }
        drive_wheel(LEFT, left, dt);
        drive_wheel(RIGHT, right, dt);
    }

    void update_odometry(float left_angle, float right_angle)
    {
        const float distance = WHEEL_RADIUS * (left_angle + right_angle) / 2.0f;
        const float turn = WHEEL_RADIUS * (right_angle - left_angle) / WHEEL_SEPARATION;
        state_.x += distance * std::cos(state_.yaw + turn / 2.0f);
        state_.y += distance * std::sin(state_.yaw + turn / 2.0f);
        state_.yaw = std::remainder(state_.yaw + turn, 2.0f * kPi);
    }

    void send_odometry()
    {
        const float left = state_.wheels[LEFT].speed;
        const float right = state_.wheels[RIGHT].speed;
        odometry_message_t message;
        message.time_us = state_.time_us;
        message.x = state_.x;
        message.y = state_.y;
        message.yaw = state_.yaw;
        message.linear = WHEEL_RADIUS * (left + right) / 2.0f;
        message.angular = WHEEL_RADIUS * (right - left) / WHEEL_SEPARATION;
        std::uint8_t frame[FRAME_MAX_SIZE];
        board_.hal.serial_write(
            frame, frame_encode(MESSAGE_ODOMETRY, &message, sizeof(message), frame));
    }

    Board& board_;
    State state_{};
};

}  // namespace test_amr
