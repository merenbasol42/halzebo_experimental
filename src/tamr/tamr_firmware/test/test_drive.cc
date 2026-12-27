/// Sürüş denetleyicisi, Gazebo ve Arduino olmadan: ölçümleri buradaki basit bir robot verir.

#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "drive.h"

namespace {

/// Kaymayan iki teker, PWM+DIR sürücülü ve doğrusal hız-tork eğrili iki motor.
struct FakeRobot {
    static constexpr double kStallTorque = 2.0;
    static constexpr double kInertia = 0.0186;  // robotun bir tekerleğe düşen payı

    double duty[2] = {};
    double speed[2] = {};
    double angle[2] = {};
    std::int32_t first_ticks = 0;

    void simulate(double dt)
    {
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
    std::int32_t ticks(int wheel) const
    {
        const auto turned = static_cast<std::int64_t>(
            std::floor(angle[wheel] / (2.0 * M_PI) * TICKS_PER_REV));
        return static_cast<std::int32_t>(static_cast<std::uint32_t>(first_ticks + turned));
    }
};

class DriveTest : public testing::Test {
protected:
    FakeRobot robot;
    Drive controller;
    std::uint32_t now_us = 0;
    bool estop = false;

    void SetUp() override { begin(); }

    void begin() { controller.begin(now_us, robot.ticks(LEFT), robot.ticks(RIGHT)); }

    void step()
    {
        controller.update(now_us, robot.ticks(LEFT), robot.ticks(RIGHT), estop);
        for (const int i : {LEFT, RIGHT}) {
            robot.duty[i] = controller.wheel(i).duty;
            ASSERT_LE(std::fabs(robot.duty[i]), 1.0);
        }
    }

    /// Denetleyiciyi 100 Hz'de çalıştırır.
    void run(double seconds)
    {
        for (int i = 0; i < std::lround(seconds * 100.0); ++i) {
            for (int j = 0; j < 10; ++j) {
                robot.simulate(0.001);
            }
            now_us += 10000u;
            step();
        }
    }

    /// Komutu 10 Hz'de yineleyerek sürer.
    void drive(float linear, float angular, double seconds)
    {
        for (int i = 0; i < std::lround(seconds * 10.0); ++i) {
            controller.command(now_us, linear, angular);
            run(0.1);
        }
    }
};

TEST_F(DriveTest, DrivesStraightAtTheCommandedSpeed)
{
    drive(0.5f, 0.0f, 3.0);
    EXPECT_NEAR(robot.velocity(), 0.5, 0.005);
    EXPECT_NEAR(robot.turn_rate(), 0.0, 0.005);
    drive(0.0f, 0.0f, 1.0);
    EXPECT_NEAR(robot.velocity(), 0.0, 0.001);
}

TEST_F(DriveTest, DrivesBackwards)
{
    drive(-0.5f, 0.0f, 3.0);
    EXPECT_NEAR(robot.velocity(), -0.5, 0.005);
    drive(0.0f, 0.0f, 1.0);
}

TEST_F(DriveTest, FollowsAnArc)
{
    drive(0.4f, 0.8f, 5.0);
    EXPECT_NEAR(robot.velocity(), 0.4, 0.005);
    EXPECT_NEAR(robot.turn_rate(), 0.8, 0.01);
    drive(0.0f, 0.0f, 1.0);
}

TEST_F(DriveTest, LimitsAcceleration)
{
    drive(1.0f, 0.0f, 0.2);
    EXPECT_LT(robot.velocity(), LINEAR_ACCELERATION * 0.2 + 0.02);
    EXPECT_GT(robot.velocity(), LINEAR_ACCELERATION * 0.2 * 0.6);
}

TEST_F(DriveTest, KeepsTheArcWhenTheCommandIsTooFast)
{
    drive(3.0f, 3.0f, 4.0);
    EXPECT_LE(robot.speed[RIGHT], MAX_WHEEL_SPEED * 1.02);
    EXPECT_NEAR(robot.velocity() / robot.turn_rate(), 1.0, 0.02);
}

TEST_F(DriveTest, StopsWhenCommandsStop)
{
    drive(0.5f, 0.0f, 2.0);
    run(0.35);  // son komuttan 0.45 s sonra: hâlâ sürüyor
    EXPECT_NEAR(robot.velocity(), 0.5, 0.01);
    EXPECT_FALSE(controller.command_timeout());
    run(0.6);
    EXPECT_NEAR(robot.velocity(), 0.0, 0.005);
    EXPECT_TRUE(controller.command_timeout());
}

TEST_F(DriveTest, EmergencyStopOverridesCommands)
{
    drive(0.8f, 0.0f, 2.0);
    estop = true;
    run(0.02);
    EXPECT_EQ(robot.duty[LEFT], 0.0);
    EXPECT_EQ(robot.duty[RIGHT], 0.0);
    drive(0.8f, 0.0f, 1.0);
    EXPECT_NEAR(robot.velocity(), 0.0, 0.01);
    EXPECT_TRUE(controller.estop());
    estop = false;
    drive(0.8f, 0.0f, 0.2);
    EXPECT_LT(robot.velocity(), LINEAR_ACCELERATION * 0.2 + 0.02);  // sıçramadan kalkar
    drive(0.8f, 0.0f, 1.5);
    EXPECT_NEAR(robot.velocity(), 0.8, 0.01);
    EXPECT_FALSE(controller.estop());
}

TEST_F(DriveTest, IgnoresInvalidCommands)
{
    controller.command(now_us, std::numeric_limits<float>::quiet_NaN(), 0.0f);
    controller.command(now_us, 0.5f, std::numeric_limits<float>::infinity());
    run(0.3);
    EXPECT_EQ(robot.velocity(), 0.0);
}

TEST_F(DriveTest, SurvivesCounterWraparound)
{
    robot.first_ticks = std::numeric_limits<std::int32_t>::max() - 1000;
    now_us = std::numeric_limits<std::uint32_t>::max() - 1000000u;
    begin();
    drive(0.5f, 0.0f, 3.0);
    EXPECT_NEAR(robot.velocity(), 0.5, 0.005);
    drive(0.0f, 0.0f, 1.0);
}

}  // namespace
