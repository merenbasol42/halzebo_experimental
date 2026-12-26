/// @file app.hpp
/// @brief tamr'ın sürüş yazılımı: hız komutunu tekerlek hızlarına çevirir, iki tekeri PI ile
///        sürer, enkoder ve IMU ölçümlerini seri porttan yollar.
///
/// Board'da `hal`'in yanında, read() işlevi halzebo::ImuSample döndüren bir `imu` bulunur.
/// Gerçek MCU'da da bu dosya, değişmeden derlenir; donanıma yalnızca Board ile erişir (hal.hpp).

#pragma once

#include <cmath>
#include <cstdint>

#include "halzebo/imu.hpp"
#include "motor.hpp"
#include "robot.h"
#include "tamr_protocol/protocol.h"

namespace tamr {

template <class Board>
class App {
public:
    explicit App(Board& board) : board_(board) {}

    void init()
    {
        state_ = State{};
        state_.time_us = board_.hal.time_us();
        state_.sent_state_us = state_.time_us;
        state_.sent_status_us = state_.time_us;
        state_.command_time_us = state_.time_us;
        state_.wheels[LEFT].ticks = board_.hal.encoder_ticks(LEFT);
        state_.wheels[RIGHT].ticks = board_.hal.encoder_ticks(RIGHT);
        set_motor_duty(board_.hal, LEFT, 0.0f);
        set_motor_duty(board_.hal, RIGHT, 0.0f);
    }

    void step()
    {
        const std::uint32_t now = board_.hal.time_us();
        const std::uint32_t elapsed = now - state_.time_us;
        const float dt = static_cast<float>(elapsed) * 1e-6f;
        state_.time_us = now;
        if (dt <= 0.0f) {
            return;  // açılıştaki ilk adım: hız henüz hesaplanamaz
        }

        receive_commands();
        measure_wheel(LEFT, dt);
        measure_wheel(RIGHT, dt);
        state_.estop = board_.hal.gpio_read(ESTOP_PIN);
        if (state_.estop) {
            stop_immediately();
        } else {
            update_target(dt);
            drive(dt);
        }

        // Yarım adım pay: gerçek saat biraz oynar, 19.999 ms'de gönderim sonraki adıma kalmasın
        const std::uint32_t due = now + elapsed / 2u;
        if (due - state_.sent_state_us >= STATE_PERIOD_US) {
            state_.sent_state_us = now;
            send_state();
        }
        if (due - state_.sent_status_us >= STATUS_PERIOD_US) {
            state_.sent_status_us = now;
            send_status();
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
        std::uint32_t sent_state_us;
        std::uint32_t sent_status_us;
        std::uint32_t command_time_us;
        frame_parser_t parser;
        velocity_message_t command;  // bilgisayarın son istediği
        velocity_message_t target;   // ivme sınırlarıyla ona yaklaşan hedef
        Wheel wheels[2];
        bool command_timeout;
        bool estop;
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
        state_.command_timeout = state_.time_us - state_.command_time_us > COMMAND_TIMEOUT_US;
        if (state_.command_timeout) {
            state_.command = {};
            // Saat başa sarınca süre dolmamış görünmesin
            state_.command_time_us = state_.time_us - COMMAND_TIMEOUT_US - 1u;
        }
    }

    void measure_wheel(std::uint8_t id, float dt)
    {
        Wheel& wheel = state_.wheels[id];
        const std::int32_t ticks = board_.hal.encoder_ticks(id);
        const auto delta = static_cast<std::int32_t>(
            static_cast<std::uint32_t>(ticks) - static_cast<std::uint32_t>(wheel.ticks));
        wheel.ticks = ticks;
        wheel.speed = static_cast<float>(delta) * (2.0f * kPi / TICKS_PER_REV) / dt;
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

    /// Acil durdurma: denetleyiciye güvenmeden sürücülerin PWM'i kesilir, motorlar kendi
    /// zıt EMK'larıyla frenler. Buton bırakılınca robot sıfırdan hızlanır.
    void stop_immediately()
    {
        state_.command = {};
        state_.target = {};
        for (std::uint8_t id = 0; id < 2; ++id) {
            state_.wheels[id].target = 0.0f;
            state_.wheels[id].integral = 0.0f;
            set_motor_duty(board_.hal, id, 0.0f);
        }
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

    void send_state()
    {
        const halzebo::ImuSample imu = board_.imu.read();
        const Wheel& left = state_.wheels[LEFT];
        const Wheel& right = state_.wheels[RIGHT];
        const state_message_t message{
            state_.time_us,
            {left.ticks, right.ticks},
            {left.speed, right.speed},
            {imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z},
            {imu.acceleration.x, imu.acceleration.y, imu.acceleration.z}};
        send(MESSAGE_STATE, message);
    }

    void send_status()
    {
        const int flags = (state_.estop ? STATUS_ESTOP : 0) |
                          (state_.command_timeout ? STATUS_COMMAND_TIMEOUT : 0);
        const status_message_t message{
            PROTOCOL_VERSION, static_cast<std::uint8_t>(flags), state_.parser.bad_frames};
        send(MESSAGE_STATUS, message);
    }

    template <class Message>
    void send(std::uint8_t type, const Message& message)
    {
        std::uint8_t frame[FRAME_MAX_SIZE];
        board_.hal.serial_write(frame, frame_encode(type, &message, sizeof(message), frame));
    }

    Board& board_;
    State state_{};
};

}  // namespace tamr
