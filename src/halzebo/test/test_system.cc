/// Eklenti Gazebo'nun içinde: havada dönen tek bir tekerlek, bir motor, bir enkoder.

#include <algorithm>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <gz/sim/Joint.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>

namespace {

std::string world(const std::string& joint, int period_us)
{
    const std::string config = testing::TempDir() + "halzebo_test_system.yaml";
    std::ofstream(config)
        << "app: " << TEST_APP << "\nperiod_us: " << period_us
        << "\nmotors: [{joint: " << joint
        << ", stall_torque: 2.0, no_load_speed: 20.0, max_torque: 1.0}]"
        << "\nencoders: [{joint: " << joint << ", ticks_per_rev: 1000}]\n";
    return R"(<?xml version="1.0"?>
<sdf version="1.10"><world name="test">
  <physics name="1ms" type="ode"><max_step_size>0.001</max_step_size>
    <real_time_factor>0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <model name="bench">
    <link name="base"/>
    <joint name="fix" type="fixed"><parent>world</parent><child>base</child></joint>
    <link name="wheel">
      <inertial><mass>1</mass>
        <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
    </link>
    <joint name="axle" type="revolute">
      <parent>base</parent><child>wheel</child><axis><xyz>0 0 1</xyz></axis>
    </joint>
    <plugin filename="halzebo-system" name="halzebo::System"><config>)" +
           config + R"(</config></plugin>
  </model>
</world></sdf>)";
}

/// Dünyayı `steps` adım koşturur, tekerleğin her adımdaki hızını döndürür. `resets` kadar
/// kez dünyayı sıfırlayıp aynı adım sayısını yineler.
std::vector<double> run(const std::string& sdf, int steps, int resets = 0)
{
    gz::sim::ServerConfig config;
    config.SetSdfString(sdf);
    gz::sim::TestFixture fixture(config);
    std::vector<double> speeds;
    gz::sim::Entity axle = gz::sim::kNullEntity;
    fixture
        .OnPreUpdate([&](const gz::sim::UpdateInfo&, gz::sim::EntityComponentManager& ecm) {
            axle = ecm.EntityByComponents(gz::sim::components::Name("axle"));
            gz::sim::Joint(axle).EnableVelocityCheck(ecm);
        })
        .OnPostUpdate([&](const gz::sim::UpdateInfo&, const gz::sim::EntityComponentManager& ecm) {
            const auto speed = gz::sim::Joint(axle).Velocity(ecm);
            speeds.push_back(speed && !speed->empty() ? speed->at(0) : 0.0);
        })
        .Finalize();
    fixture.Server()->Run(true, steps, false);
    for (int i = 0; i < resets; ++i) {
        fixture.Server()->ResetAll();
        fixture.Server()->Run(true, steps, false);
    }
    return speeds;
}

TEST(System, AppDrivesTheWheelThroughTheMotorModel)
{
    const auto speeds = run(world("axle", 10000), 1000);
    ASSERT_EQ(speeds.size(), 1000u);
    // Akım sınırındayken ivme sabit: max_torque / atalet = 100 rad/s²
    EXPECT_NEAR(speeds[50], 5.0, 0.3);
    // Yüksüz hıza yaklaşır, geçmez
    EXPECT_GT(speeds[299], 15.0);
    EXPECT_LT(speeds[299], 20.0);
    // duty 0 iken motor frenler
    EXPECT_NEAR(speeds[999], 0.0, 0.1);
}

TEST(System, SameRunGivesBitIdenticalResult)
{
    EXPECT_EQ(run(world("axle", 10000), 1000), run(world("axle", 10000), 1000));
}

TEST(System, WorldResetRebootsTheMcu)
{
    const auto speeds = run(world("axle", 10000), 1000, 1);
    ASSERT_GT(speeds.size(), 1900u);
    // Uygulama açılıştan başlar: tekerlek yeniden hızlanır, sonra yine durur
    EXPECT_GT(*std::max_element(speeds.begin() + 1000, speeds.end()), 15.0);
    EXPECT_NEAR(speeds.back(), 0.0, 0.1);
}

TEST(System, BadConfigurationLeavesTheModelAloneAndSaysWhy)
{
    testing::internal::CaptureStderr();
    EXPECT_EQ(run(world("no_such_joint", 10000), 100), std::vector<double>(100, 0.0));
    const std::string missing = testing::internal::GetCapturedStderr();
    EXPECT_NE(missing.find("'no_such_joint' eklemi yok"), std::string::npos) << missing;
    EXPECT_NE(missing.find("axle"), std::string::npos) << missing;

    testing::internal::CaptureStderr();
    EXPECT_EQ(run(world("axle", 1500), 100), std::vector<double>(100, 0.0));
    const std::string uneven = testing::internal::GetCapturedStderr();
    EXPECT_NE(uneven.find("tam katı olmalı"), std::string::npos) << uneven;
}

}  // namespace
