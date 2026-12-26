/// tamr'ın MCU kodu, Gazebo olmadan. HAL'i buradaki basit bir robot karşılar:
/// "aynı kod, iki ortam"ın ikincisi.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "app.hpp"
#include "halzebo/hal.hpp"
#include "robot.h"
#include "tamr_protocol/protocol.h"

namespace {

/// Kaymayan iki teker, PWM+DIR sürücülü ve doğrusal hız-tork eğrili iki motor.
struct FakeRobot : halzebo::Hal<FakeRobot> {
    static constexpr double kStallTorque = 2.0;
    static constexpr double kInertia = 0.0186;  // robotun bir tekerleğe düşen payı

    std::uint32_t time_us_now = 0;
    std::int32_t first_ticks = 0;
    double pwm[2] = {};
    bool gpio[2] = {};
    bool estop = false;
    double speed[2] = {};
    double angle[2] = {};
    std::vector<std::uint8_t> to_mcu;
    std::vector<std::uint8_t> from_mcu;

    void simulate(double dt)
    {
        const double duty[2] = {
            gpio[LEFT_DIR_PIN] ? pwm[LEFT_PWM_CHANNEL] : -pwm[LEFT_PWM_CHANNEL],
            gpio[RIGHT_DIR_PIN] ? pwm[RIGHT_PWM_CHANNEL] : -pwm[RIGHT_PWM_CHANNEL]};
        for (int i = 0; i < 2; ++i) {
            speed[i] += kStallTorque * (duty[i] - speed[i] / NO_LOAD_SPEED) / kInertia * dt;
            angle[i] += speed[i] * dt;
        }
    }
    double velocity() const { return WHEEL_RADIUS * (speed[LEFT] + speed[RIGHT]) / 2.0; }
    double turn_rate() const
    {
        return WHEEL_RADIUS * (speed[RIGHT] - speed[LEFT]) / WHEEL_SEPARATION;
    }

    void pwm_write_impl(std::uint8_t channel, float duty)
    {
        ASSERT_LT(channel, 2);
        ASSERT_GE(duty, 0.0f);
        ASSERT_LE(duty, 1.0f);
        pwm[channel] = duty;
    }
    void gpio_write_impl(std::uint8_t pin, bool level)
    {
        ASSERT_LT(pin, 2);
        gpio[pin] = level;
    }
    bool gpio_read_impl(std::uint8_t pin)
    {
        EXPECT_EQ(pin, ESTOP_PIN);
        return estop;
    }
    std::int32_t encoder_ticks_impl(std::uint8_t encoder)
    {
        const auto ticks = static_cast<std::int64_t>(
            std::floor(angle[encoder] / (2.0 * M_PI) * TICKS_PER_REV));
        return static_cast<std::int32_t>(static_cast<std::uint32_t>(first_ticks + ticks));
    }
    std::uint32_t time_us_impl() { return time_us_now; }
    std::size_t serial_read_impl(std::uint8_t* data, std::size_t size)
    {
        const auto count = std::min(size, to_mcu.size());
        std::copy_n(to_mcu.begin(), count, data);
        to_mcu.erase(to_mcu.begin(), to_mcu.begin() + static_cast<long>(count));
        return count;
    }
    std::size_t serial_write_impl(const std::uint8_t* data, std::size_t size)
    {
        from_mcu.insert(from_mcu.end(), data, data + size);
        return size;
    }
};

struct FakeImu {
    halzebo::ImuSample sample;
    halzebo::ImuSample read() const { return sample; }
};

struct TestBoard {
    FakeRobot hal;
    FakeImu imu;
};

class Firmware : public testing::Test {
protected:
    TestBoard board;
    FakeRobot& robot = board.hal;
    tamr::App<TestBoard> app{board};

    void SetUp() override { app.init(); }

    void send(float linear, float angular)
    {
        const velocity_message_t message{linear, angular};
        std::uint8_t frame[FRAME_MAX_SIZE];
        const auto size = frame_encode(MESSAGE_VELOCITY, &message, sizeof(message), frame);
        robot.to_mcu.insert(robot.to_mcu.end(), frame, frame + size);
    }

    /// MCU'yu 100 Hz'de çalıştırır.
    void run(double seconds)
    {
        for (int i = 0; i < std::lround(seconds * 100.0); ++i) {
            for (int j = 0; j < 10; ++j) {
                robot.simulate(0.001);
            }
            robot.time_us_now += 10000u;
            app.step();
        }
    }

    /// Komutu 10 Hz'de yineleyerek sürer.
    void drive(float linear, float angular, double seconds)
    {
        for (int i = 0; i < std::lround(seconds * 10.0); ++i) {
            send(linear, angular);
            run(0.1);
        }
    }

    template <class Message>
    Message last(std::uint8_t type)
    {
        frame_parser_t parser{};
        std::optional<Message> found;
        for (const auto byte : robot.from_mcu) {
            Message message;
            if (frame_push(&parser, byte) &&
                frame_read(&parser, type, &message, sizeof(message))) {
                found = message;
            }
        }
        EXPECT_TRUE(found.has_value());
        return found.value_or(Message{});
    }
    state_message_t last_state() { return last<state_message_t>(MESSAGE_STATE); }
    status_message_t last_status() { return last<status_message_t>(MESSAGE_STATUS); }

    /// Robot dururken: bilgisayara yollanan tikler, tekerleklerin gerçekte döndüğü kadardır.
    void expect_ticks_match_robot()
    {
        const auto state = last_state();
        for (const int i : {LEFT, RIGHT}) {
            const auto turned = static_cast<std::int32_t>(
                static_cast<std::uint32_t>(state.ticks[i]) -
                static_cast<std::uint32_t>(robot.first_ticks));
            EXPECT_NEAR(turned, robot.angle[i] / (2.0 * M_PI) * TICKS_PER_REV, 2.0);
        }
    }
};

TEST_F(Firmware, DrivesStraightAtTheCommandedSpeed)
{
    drive(0.5f, 0.0f, 3.0);
    EXPECT_NEAR(robot.velocity(), 0.5, 0.005);
    EXPECT_NEAR(robot.turn_rate(), 0.0, 0.005);
    drive(0.0f, 0.0f, 1.0);
    EXPECT_NEAR(robot.velocity(), 0.0, 0.001);
    expect_ticks_match_robot();
}

TEST_F(Firmware, DrivesBackwards)
{
    drive(-0.5f, 0.0f, 3.0);
    EXPECT_NEAR(robot.velocity(), -0.5, 0.005);
    drive(0.0f, 0.0f, 1.0);
    expect_ticks_match_robot();
}

TEST_F(Firmware, FollowsAnArc)
{
    drive(0.4f, 0.8f, 5.0);
    EXPECT_NEAR(robot.velocity(), 0.4, 0.005);
    EXPECT_NEAR(robot.turn_rate(), 0.8, 0.01);
    drive(0.0f, 0.0f, 1.0);
    expect_ticks_match_robot();
}

TEST_F(Firmware, LimitsAcceleration)
{
    drive(1.0f, 0.0f, 0.2);
    EXPECT_LT(robot.velocity(), LINEAR_ACCELERATION * 0.2 + 0.02);
    EXPECT_GT(robot.velocity(), LINEAR_ACCELERATION * 0.2 * 0.6);
}

TEST_F(Firmware, KeepsTheArcWhenTheCommandIsTooFast)
{
    drive(3.0f, 3.0f, 4.0);
    EXPECT_LE(robot.speed[RIGHT], MAX_WHEEL_SPEED * 1.02);
    EXPECT_NEAR(robot.velocity() / robot.turn_rate(), 1.0, 0.02);
}

TEST_F(Firmware, StopsWhenCommandsStop)
{
    drive(0.5f, 0.0f, 2.0);
    run(0.35);  // son komuttan 0.45 s sonra: hâlâ sürüyor
    EXPECT_NEAR(robot.velocity(), 0.5, 0.01);
    EXPECT_EQ(last_status().flags & STATUS_COMMAND_TIMEOUT, 0);
    run(0.6);
    EXPECT_NEAR(robot.velocity(), 0.0, 0.005);
    EXPECT_NE(last_status().flags & STATUS_COMMAND_TIMEOUT, 0);
}

TEST_F(Firmware, EmergencyStopOverridesCommands)
{
    drive(0.8f, 0.0f, 2.0);
    robot.estop = true;
    run(0.02);
    EXPECT_EQ(robot.pwm[LEFT], 0.0);
    EXPECT_EQ(robot.pwm[RIGHT], 0.0);
    drive(0.8f, 0.0f, 1.0);
    EXPECT_NEAR(robot.velocity(), 0.0, 0.01);
    EXPECT_NE(last_status().flags & STATUS_ESTOP, 0);
    robot.estop = false;
    drive(0.8f, 0.0f, 0.2);
    EXPECT_LT(robot.velocity(), LINEAR_ACCELERATION * 0.2 + 0.02);  // sıçramadan kalkar
    drive(0.8f, 0.0f, 1.5);
    EXPECT_NEAR(robot.velocity(), 0.8, 0.01);
    EXPECT_EQ(last_status().flags & STATUS_ESTOP, 0);
}

TEST_F(Firmware, ReportsMeasurements)
{
    board.imu.sample = {{0.1f, 0.2f, 0.3f}, {1.0f, 2.0f, 9.8f}};
    drive(0.5f, 0.0f, 2.0);
    const auto state = last_state();
    EXPECT_EQ(state.time_us, robot.time_us_now);
    EXPECT_NEAR(state.wheel_speed[LEFT], 0.5 / WHEEL_RADIUS, 0.1);
    EXPECT_NEAR(state.wheel_speed[RIGHT], 0.5 / WHEEL_RADIUS, 0.1);
    EXPECT_FLOAT_EQ(state.angular_velocity[2], 0.3f);
    EXPECT_FLOAT_EQ(state.acceleration[2], 9.8f);
    EXPECT_EQ(last_status().protocol_version, PROTOCOL_VERSION);
}

TEST_F(Firmware, ReportsSteadilyWhenTheClockJitters)
{
    // Gerçek kartta adımlar birkaç mikrosaniye oynar; Gazebo'da hep tam 10 ms'dir
    const std::uint32_t start = robot.time_us_now;
    for (std::uint32_t i = 1; i <= 100; ++i) {
        robot.time_us_now = start + i * 10000u + (i * 7u) % 5u;
        app.step();
    }
    frame_parser_t parser{};
    int states = 0;
    int statuses = 0;
    for (const auto byte : robot.from_mcu) {
        if (frame_push(&parser, byte)) {
            states += parser.buffer[1] == MESSAGE_STATE;
            statuses += parser.buffer[1] == MESSAGE_STATUS;
        }
    }
    EXPECT_EQ(states, 50);
    EXPECT_EQ(statuses, 5);
}

TEST_F(Firmware, IgnoresCorruptAndInvalidCommands)
{
    send(0.5f, 0.0f);
    robot.to_mcu[4] ^= 0x01;
    send(std::numeric_limits<float>::quiet_NaN(), 0.0f);
    run(0.3);
    EXPECT_EQ(robot.velocity(), 0.0);
    EXPECT_EQ(last_status().bad_frames, 1);
    // Bozuk baytlardan sonraki sağlam komut kaybolmaz
    robot.to_mcu = {0xA5, 0xFF, 0xFF, 0x00};
    send(0.5f, 0.0f);
    run(0.3);
    EXPECT_GT(robot.velocity(), 0.2);
}

TEST_F(Firmware, SurvivesCounterWraparound)
{
    robot.first_ticks = std::numeric_limits<std::int32_t>::max() - 1000;
    robot.time_us_now = std::numeric_limits<std::uint32_t>::max() - 1000000u;
    app.init();
    drive(0.5f, 0.0f, 3.0);
    EXPECT_NEAR(robot.velocity(), 0.5, 0.005);
    drive(0.0f, 0.0f, 1.0);
    expect_ticks_match_robot();
}

}  // namespace
