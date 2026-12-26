/// Kasva'nın MCU kodu, Gazebo olmadan. hal.h'yi buradaki basit bir robot karşılar:
/// "aynı kod, iki ortam"ın ikincisi.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "halzebo/hal.h"
#include "protocol.h"
#include "robot.h"

namespace {

/// Kaymayan iki teker, doğrusal hız-tork eğrili iki motor.
struct FakeRobot {
    static constexpr double kStallTorque = 12.0;
    static constexpr double kInertia = 0.125;  // robotun bir tekerleğe düşen payı

    std::uint32_t time_us = 0;
    std::int32_t first_ticks = 0;
    double duty[2] = {};
    double speed[2] = {};
    double angle[2] = {};
    double x = 0.0, y = 0.0, yaw = 0.0;
    std::vector<std::uint8_t> to_mcu;
    std::vector<std::uint8_t> from_mcu;

    void simulate(double dt)
    {
        for (int i = 0; i < 2; ++i) {
            speed[i] += kStallTorque * (duty[i] - speed[i] / NO_LOAD_SPEED) / kInertia * dt;
            angle[i] += speed[i] * dt;
        }
        yaw += turn_rate() * dt;
        x += velocity() * std::cos(yaw) * dt;
        y += velocity() * std::sin(yaw) * dt;
    }
    double velocity() const { return WHEEL_RADIUS * (speed[LEFT] + speed[RIGHT]) / 2.0; }
    double turn_rate() const
    {
        return WHEEL_RADIUS * (speed[RIGHT] - speed[LEFT]) / WHEEL_SEPARATION;
    }
};

FakeRobot robot;

class Firmware : public testing::Test {
protected:
    void SetUp() override
    {
        robot = FakeRobot();
        app_init();
    }

    static void send(float linear, float angular)
    {
        const velocity_message_t message{linear, angular};
        std::uint8_t frame[FRAME_MAX_SIZE];
        const auto size = frame_encode(MESSAGE_VELOCITY, &message, sizeof(message), frame);
        robot.to_mcu.insert(robot.to_mcu.end(), frame, frame + size);
    }

    /// MCU'yu 100 Hz'de çalıştırır.
    static void run(double seconds)
    {
        for (int i = 0; i < std::lround(seconds * 100.0); ++i) {
            for (int j = 0; j < 10; ++j) {
                robot.simulate(0.001);
            }
            robot.time_us += 10000u;
            app_step();
        }
    }

    /// Komutu 10 Hz'de yineleyerek sürer.
    static void drive(float linear, float angular, double seconds)
    {
        for (int i = 0; i < std::lround(seconds * 10.0); ++i) {
            send(linear, angular);
            run(0.1);
        }
    }

    static odometry_message_t last_odometry()
    {
        frame_parser_t parser{};
        std::optional<odometry_message_t> last;
        for (const auto byte : robot.from_mcu) {
            odometry_message_t message;
            if (frame_push(&parser, byte) &&
                frame_read(&parser, MESSAGE_ODOMETRY, &message, sizeof(message))) {
                last = message;
            }
        }
        EXPECT_TRUE(last.has_value());
        return last.value_or(odometry_message_t{});
    }

    static void expect_odometry_matches_robot()
    {
        const auto odometry = last_odometry();
        EXPECT_NEAR(odometry.x, robot.x, 0.005);
        EXPECT_NEAR(odometry.y, robot.y, 0.005);
        EXPECT_NEAR(std::remainder(odometry.yaw - robot.yaw, 2.0 * M_PI), 0.0, 0.005);
    }
};

TEST_F(Firmware, DrivesStraightAtTheCommandedSpeed)
{
    drive(0.5f, 0.0f, 3.0);
    EXPECT_NEAR(robot.velocity(), 0.5, 0.005);
    EXPECT_NEAR(robot.turn_rate(), 0.0, 0.005);
    drive(0.0f, 0.0f, 1.0);
    EXPECT_NEAR(robot.velocity(), 0.0, 0.001);
    expect_odometry_matches_robot();
}

TEST_F(Firmware, FollowsAnArc)
{
    drive(0.4f, 0.8f, 5.0);
    EXPECT_NEAR(robot.velocity(), 0.4, 0.005);
    EXPECT_NEAR(robot.turn_rate(), 0.8, 0.01);
    drive(0.0f, 0.0f, 1.0);
    expect_odometry_matches_robot();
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
    run(0.6);
    EXPECT_NEAR(robot.velocity(), 0.0, 0.005);
}

TEST_F(Firmware, IgnoresCorruptAndInvalidCommands)
{
    send(0.5f, 0.0f);
    robot.to_mcu[4] ^= 0x01;
    send(std::numeric_limits<float>::quiet_NaN(), 0.0f);
    run(0.3);
    EXPECT_EQ(robot.velocity(), 0.0);
    // Bozuk baytlardan sonraki sağlam komut kaybolmaz
    robot.to_mcu = {0xA5, 0xFF, 0xFF, 0x00};
    send(0.5f, 0.0f);
    run(0.3);
    EXPECT_GT(robot.velocity(), 0.2);
}

TEST_F(Firmware, SurvivesCounterWraparound)
{
    robot.first_ticks = std::numeric_limits<std::int32_t>::max() - 1000;
    robot.time_us = std::numeric_limits<std::uint32_t>::max() - 1000000u;
    app_init();
    drive(0.5f, 0.0f, 3.0);
    EXPECT_NEAR(robot.velocity(), 0.5, 0.005);
    drive(0.0f, 0.0f, 1.0);
    expect_odometry_matches_robot();
}

}  // namespace

// --- hal.h'nin bu testteki karşılığı ---

void hal_motor_set_duty(std::uint8_t motor, float duty)
{
    ASSERT_LT(motor, 2);
    ASSERT_LE(std::abs(duty), 1.0f);
    robot.duty[motor] = duty;
}

std::int32_t hal_encoder_ticks(std::uint8_t encoder)
{
    const auto ticks = static_cast<std::int64_t>(
        std::floor(robot.angle[encoder] / (2.0 * M_PI) * TICKS_PER_REV));
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(robot.first_ticks + ticks));
}

std::uint32_t hal_time_us() { return robot.time_us; }

std::size_t hal_serial_read(std::uint8_t* data, std::size_t size)
{
    const auto count = std::min(size, robot.to_mcu.size());
    std::copy_n(robot.to_mcu.begin(), count, data);
    robot.to_mcu.erase(robot.to_mcu.begin(), robot.to_mcu.begin() + static_cast<long>(count));
    return count;
}

std::size_t hal_serial_write(const std::uint8_t* data, std::size_t size)
{
    robot.from_mcu.insert(robot.from_mcu.end(), data, data + size);
    return size;
}
