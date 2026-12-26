#include <cmath>
#include <optional>

#include <gtest/gtest.h>

#include "tamr_base/odometry.hpp"

namespace {

constexpr double kRadius = 0.07;
constexpr double kSeparation = 0.32;
constexpr double kPeriod = 0.02;

/// Sabit hızla giden bir robotun tekerleklerini ve jiroskobunu üretir.
struct Robot {
    tamr_base::Odometry odometry{kRadius, kSeparation};
    double left = 0.0, right = 0.0, time = 100.0;
    bool gyro = false;
    double gyro_bias = 0.0;
    double wheel_slip = 0.0;  // dönerken tekerleklerin boşa döndüğü oran

    void drive(double linear, double angular, double seconds)
    {
        for (int i = 0; i < std::lround(seconds / kPeriod); ++i) {
            const double turn = angular * (1.0 + wheel_slip) * kSeparation / 2.0;
            left += (linear - turn) / kRadius * kPeriod;
            right += (linear + turn) / kRadius * kPeriod;
            time += kPeriod;
            update(angular);
        }
    }
    void update(double angular)
    {
        odometry.update(left, right, time,
                        gyro ? std::optional(angular + gyro_bias) : std::nullopt);
    }
};

TEST(Odometry, DrivesStraight)
{
    Robot robot;
    robot.update(0.0);
    robot.drive(0.5, 0.0, 4.0);
    EXPECT_NEAR(robot.odometry.x(), 2.0, 1e-9);
    EXPECT_NEAR(robot.odometry.y(), 0.0, 1e-9);
    EXPECT_NEAR(robot.odometry.linear(), 0.5, 1e-9);
}

TEST(Odometry, FollowsAnArc)
{
    // 1 m yarıçaplı yarım daire: karşı tarafta, ters yöne bakarak biter
    Robot robot;
    robot.update(0.0);
    robot.drive(0.5, 0.5, M_PI / 0.5);
    EXPECT_NEAR(robot.odometry.x(), 0.0, 0.01);
    EXPECT_NEAR(robot.odometry.y(), 2.0, 0.01);
    EXPECT_NEAR(std::fabs(robot.odometry.yaw()), M_PI, 0.01);
    EXPECT_NEAR(robot.odometry.angular(), 0.5, 1e-9);
}

TEST(Odometry, FirstMeasurementIsOnlyTheStartingPoint)
{
    Robot robot;
    robot.left = 500.0;  // düğüm, robot çoktan yol almışken açıldı
    robot.right = 700.0;
    robot.update(0.0);
    EXPECT_EQ(robot.odometry.x(), 0.0);
    EXPECT_EQ(robot.odometry.yaw(), 0.0);
}

TEST(Odometry, GyroIgnoresWheelSlip)
{
    Robot robot;
    robot.wheel_slip = 0.2;
    robot.gyro = true;
    robot.update(0.0);
    robot.drive(0.0, 0.5, 2.0);
    EXPECT_NEAR(robot.odometry.yaw(), 1.0, 0.01);
}

TEST(Odometry, LearnsGyroBiasWhileStanding)
{
    Robot robot;
    robot.gyro = true;
    robot.gyro_bias = 0.05;
    robot.update(0.0);
    robot.drive(0.0, 0.0, 15.0);
    EXPECT_EQ(robot.odometry.yaw(), 0.0);  // dururken dönmez
    robot.drive(0.5, 0.0, 10.0);
    EXPECT_NEAR(robot.odometry.yaw(), 0.0, 0.005);  // düzeltilmese 0.5 olurdu
}

}  // namespace
