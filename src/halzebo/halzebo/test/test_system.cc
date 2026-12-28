/// Eklenti Gazebo'nun içinde: test_app.cc'yi yükler, sırayla çağırır, hataları bildirir.

#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>

#include "halzebo/gazebo_imu.hpp"

namespace {

const std::string kApp = std::string("<app>") + TEST_APP + "</app>";

/// `fields`: <plugin>'in içi
std::string world_with(const std::string& fields)
{
    return R"(<?xml version="1.0"?>
<sdf version="1.10"><world name="test">
  <physics name="1ms" type="ode"><max_step_size>0.001</max_step_size>
    <real_time_factor>0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <model name="bench"><link name="base"/>
    <plugin filename="halzebo-system" name="halzebo::System">)" +
           fields + R"(</plugin>
  </model>
</world></sdf>)";
}

std::string world(const std::string& components = "", int period_us = 10000)
{
    return world_with(kApp + "<period_us>" + std::to_string(period_us) + "</period_us>" +
                      components);
}

/// `steps` adım koşturur, terminale yazılanları döndürür; `resets` kadar kez dünyayı sıfırlayıp
/// yineler. Gazebo her durumda açık kalmalıdır.
std::string run(const std::string& sdf, int steps, int resets = 0)
{
    gz::sim::ServerConfig config;
    config.SetSdfString(sdf);
    testing::internal::CaptureStderr();
    {
        gz::sim::Server server(config);
        EXPECT_TRUE(server.Run(true, steps, false));
        for (int i = 0; i < resets; ++i) {
            server.ResetAll();
            EXPECT_TRUE(server.Run(true, steps, false));
        }
    }
    return testing::internal::GetCapturedStderr();
}

int count(const std::string& text, const std::string& part)
{
    int found = 0;
    for (auto at = text.find(part); at != std::string::npos; at = text.find(part, at + 1)) {
        ++found;
    }
    return found;
}

TEST(System, ComponentsRunEveryPhysicsStepBeforeTheApp)
{
    const std::string output =
        run(world("<component type=\"X\"/><component type=\"Y\"/>"), 100);
    // Komponentler yazıldıkları sırayla eklenir, liste kapanır, sonra 10 adımda bir step; ilk
    // adımda komponentler init'ten de önce
    EXPECT_NE(output.find("XYC uis" + std::string(10, 'u') + "s" + std::string(10, 'u') + "s"),
              std::string::npos)
        << output;
}

TEST(System, WorldResetRebootsTheBoard)
{
    EXPECT_EQ(count(run(world(), 50, 2), "C uis"), 3);
}

TEST(System, ErrorsNameTheField)
{
    const auto expect_error = [](const std::string& fields, const std::string& message) {
        const std::string output = run(world_with(fields), 10);
        EXPECT_NE(output.find(message), std::string::npos) << output;
        EXPECT_NE(output.find("MCU uygulaması çalışmıyor"), std::string::npos) << output;
    };
    expect_error("<period_us>1000</period_us>", "<app> eksik");
    expect_error(kApp, "<period_us> eksik");
    expect_error(kApp + "<period_us>1000x</period_us>", "<period_us> okunamadı: '1000x'");
    expect_error(kApp + "<period_us>0</period_us>", "<period_us> sıfırdan büyük olmalı");
    expect_error(kApp + "<period_us>1000</period_us><seri>/tmp/x</seri>",
                 "bilinmeyen alan <seri>");
}

TEST(System, AComponentNeedsAType)
{
    const std::string output = run(world("<component/>"), 10);
    EXPECT_NE(output.find("'type' eksik"), std::string::npos) << output;
}

TEST(System, AFailingComponentStopsTheAppAndGazeboGoesOn)
{
    // Komponent 200. adımda, türü kendi .so'sunda tanımlı bir istisna atar
    const std::string output = run(world(), 300);
    EXPECT_EQ(count(output, "komponent bozuldu"), 1) << output;
    EXPECT_NE(output.find("MCU uygulaması çalışmıyor"), std::string::npos) << output;
}

TEST(System, ThePeriodMustBeAMultipleOfThePhysicsStep)
{
    const std::string output = run(world("", 1500), 10);
    EXPECT_NE(output.find("tam katı olmalı"), std::string::npos) << output;
}

TEST(Imu, MeasuresGravityInTheBodyFrame)
{
    // Biri x ekseninde 90° yatırılıp sabitlenmiş, öbürü düşen iki cisim
    const auto body = [](const std::string& name, const std::string& pose,
                         const std::string& extra) {
        return "<model name=\"" + name + "\"><pose>" + pose + "</pose><link name=\"" + name +
               "\"/>" + extra + "</model>";
    };
    gz::sim::ServerConfig config;
    config.SetSdfString(
        R"(<?xml version="1.0"?><sdf version="1.10"><world name="test">
  <physics name="1ms" type="ode"><max_step_size>0.001</max_step_size></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>)" +
        body("tilted", "0 0 0 1.5707963 0 0",
             "<joint name=\"fix\" type=\"fixed\">"
             "<parent>world</parent><child>tilted</child></joint>") +
        body("falling", "5 0 100 0 0 0", "") + "</world></sdf>");
    halzebo::GazeboImu tilted("tilted");
    halzebo::GazeboImu falling("falling");
    halzebo::GazeboImu lost("rotor");
    std::string error;
    gz::sim::TestFixture fixture(config);
    fixture
        .OnPreUpdate([&](const gz::sim::UpdateInfo&, gz::sim::EntityComponentManager& ecm) {
            const auto model = [&](const char* name) {
                return gz::sim::Model(ecm.EntityByComponents(
                    gz::sim::components::Name(name), gz::sim::components::Model()));
            };
            tilted.update(ecm, model("tilted"));
            falling.update(ecm, model("falling"));
            try {
                lost.update(ecm, model("falling"));
            } catch (const std::runtime_error& e) {
                error = e.what();
            }
        })
        .Finalize();
    fixture.Server()->Run(true, 100, false);
    EXPECT_NEAR(tilted.read().acceleration.x, 0.0, 0.01);
    EXPECT_NEAR(tilted.read().acceleration.y, 9.8, 0.01);
    EXPECT_NEAR(tilted.read().acceleration.z, 0.0, 0.01);
    EXPECT_NEAR(falling.read().acceleration.z, 0.0, 0.01);
    EXPECT_NE(error.find("'rotor' gövdesi yok"), std::string::npos) << error;
}

}  // namespace
