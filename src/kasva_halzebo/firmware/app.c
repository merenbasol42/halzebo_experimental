/// @file app.c
/// @brief Kasva'nın sürüş yazılımı: hız komutunu tekerlek hızlarına çevirir, iki tekeri
///        PI ile sürer, enkoderlerden odometri üretir.
///
/// Gerçek MCU'da da bu dosya, değişmeden derlenir; donanıma yalnızca hal.h ile erişir.

#include <math.h>
#include <string.h>

#include "halzebo/hal.h"
#include "protocol.h"
#include "robot.h"

#define PI 3.14159265f

typedef struct {
    int32_t ticks;
    float speed;     // ölçülen, rad/s
    float target;    // istenen, rad/s
    float integral;  // duty
} wheel_t;

static struct {
    uint32_t time_us;
    uint32_t odometry_time_us;
    uint32_t command_time_us;
    frame_parser_t parser;
    velocity_message_t command;  // Edge'in son istediği
    velocity_message_t target;   // ivme sınırlarıyla ona yaklaşan hedef
    wheel_t wheels[2];
    float x, y, yaw;
} state;

static float clampf(float value, float low, float high)
{
    return fminf(fmaxf(value, low), high);
}

static void receive_commands(void)
{
    uint8_t byte;
    while (hal_serial_read(&byte, 1) == 1) {
        velocity_message_t message;
        if (frame_push(&state.parser, byte) &&
            frame_read(&state.parser, MESSAGE_VELOCITY, &message, sizeof(message)) &&
            isfinite(message.linear) && isfinite(message.angular)) {
            state.command = message;
            state.command_time_us = state.time_us;
        }
    }
    if (state.time_us - state.command_time_us > COMMAND_TIMEOUT_US) {
        state.command = (velocity_message_t){0};
        // Saat başa sarınca süre dolmamış görünmesin
        state.command_time_us = state.time_us - COMMAND_TIMEOUT_US - 1u;
    }
}

/// Tekerleğin son çağrıdan beri döndüğü açı; hızını da günceller.
static float measure_wheel(uint8_t id, float dt)
{
    wheel_t* wheel = &state.wheels[id];
    const int32_t ticks = hal_encoder_ticks(id);
    const int32_t delta = (int32_t)((uint32_t)ticks - (uint32_t)wheel->ticks);
    wheel->ticks = ticks;
    const float angle = (float)delta * (2.0f * PI / TICKS_PER_REV);
    wheel->speed = angle / dt;
    return angle;
}

static void drive_wheel(uint8_t id, float target, float dt)
{
    wheel_t* wheel = &state.wheels[id];
    if (target == 0.0f && wheel->speed == 0.0f) {
        wheel->integral = 0.0f;
    }
    // İleri besleme motor modelinden gereken duty'yi hesaplar, PI kalan farkı kapatır
    const float acceleration = (target - wheel->target) / dt;
    const float feedforward = target / NO_LOAD_SPEED + ACCELERATION_GAIN * acceleration;
    wheel->target = target;
    const float error = target - wheel->speed;
    const float integral = wheel->integral + SPEED_KI * error * dt;
    const float duty = feedforward + SPEED_KP * error + integral;
    // Çıkış doymuşken integrali büyütme
    if (fabsf(duty) < 1.0f || fabsf(integral) < fabsf(wheel->integral)) {
        wheel->integral = integral;
    }
    hal_motor_set_duty(id, clampf(duty, -1.0f, 1.0f));
}

static void update_target(float dt)
{
    // Sıfırdan uzaklaşırken hızlanma, yaklaşırken yavaşlama sınırı geçerli
    const float current = state.target.linear;
    const float change = state.command.linear - current;
    const bool braking = change * current < 0.0f;
    const float linear_step = (braking ? LINEAR_DECELERATION : LINEAR_ACCELERATION) * dt;
    const float angular_step = ANGULAR_ACCELERATION * dt;
    state.target.linear += clampf(change, -linear_step, linear_step);
    state.target.angular +=
        clampf(state.command.angular - state.target.angular, -angular_step, angular_step);
}

static void drive(float dt)
{
    const float turn = state.target.angular * WHEEL_SEPARATION / 2.0f;
    float left = (state.target.linear - turn) / WHEEL_RADIUS;
    float right = (state.target.linear + turn) / WHEEL_RADIUS;
    // İkisini birlikte küçült: robot yavaşlar ama istenen yaydan çıkmaz
    const float fastest = fmaxf(fabsf(left), fabsf(right));
    if (fastest > MAX_WHEEL_SPEED) {
        left *= MAX_WHEEL_SPEED / fastest;
        right *= MAX_WHEEL_SPEED / fastest;
    }
    drive_wheel(LEFT, left, dt);
    drive_wheel(RIGHT, right, dt);
}

static void update_odometry(float left_angle, float right_angle)
{
    const float distance = WHEEL_RADIUS * (left_angle + right_angle) / 2.0f;
    const float turn = WHEEL_RADIUS * (right_angle - left_angle) / WHEEL_SEPARATION;
    state.x += distance * cosf(state.yaw + turn / 2.0f);
    state.y += distance * sinf(state.yaw + turn / 2.0f);
    state.yaw = remainderf(state.yaw + turn, 2.0f * PI);
}

static void send_odometry(void)
{
    const float left = state.wheels[LEFT].speed;
    const float right = state.wheels[RIGHT].speed;
    const odometry_message_t message = {
        .time_us = state.time_us,
        .x = state.x,
        .y = state.y,
        .yaw = state.yaw,
        .linear = WHEEL_RADIUS * (left + right) / 2.0f,
        .angular = WHEEL_RADIUS * (right - left) / WHEEL_SEPARATION,
    };
    uint8_t frame[FRAME_MAX_SIZE];
    hal_serial_write(frame, frame_encode(MESSAGE_ODOMETRY, &message, sizeof(message), frame));
}

void app_init(void)
{
    memset(&state, 0, sizeof(state));
    state.time_us = hal_time_us();
    state.odometry_time_us = state.time_us;
    state.command_time_us = state.time_us;
    state.wheels[LEFT].ticks = hal_encoder_ticks(LEFT);
    state.wheels[RIGHT].ticks = hal_encoder_ticks(RIGHT);
    hal_motor_set_duty(LEFT, 0.0f);
    hal_motor_set_duty(RIGHT, 0.0f);
}

void app_step(void)
{
    const uint32_t now = hal_time_us();
    const float dt = (float)(now - state.time_us) * 1e-6f;
    state.time_us = now;
    if (dt <= 0.0f) {
        return;  // açılıştaki ilk adım: hız henüz hesaplanamaz
    }

    receive_commands();
    update_odometry(measure_wheel(LEFT, dt), measure_wheel(RIGHT, dt));
    update_target(dt);
    drive(dt);

    if (now - state.odometry_time_us >= ODOMETRY_PERIOD_US) {
        state.odometry_time_us = now;
        send_odometry();
    }
}
