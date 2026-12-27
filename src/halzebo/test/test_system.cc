/// Eklenti Gazebo'nun içinde: havada dönen tek bir tekerlek, bir motor, bir enkoder.

#include <algorithm>
#include <chrono>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/VisualCmd.hh>
#include <gz/transport/Node.hh>

#include "halzebo/gazebo_imu.hpp"

namespace {

std::string world(
    const std::string& joint, int period_us, int pwm_channel = 0,
    const std::string& app = TEST_APP, const std::string& inputs = "",
    const std::string& wheel = "wheel", const std::string& outputs = "{pin: 7}")
{
    const std::string config = testing::TempDir() + "halzebo_test_system.yaml";
    std::ofstream(config)
        << "app: " << app << "\nperiod_us: " << period_us
        << "\nmotors: [{joint: " << joint
        << ", driver: {type: pwm_dir, pwm: " << pwm_channel << ", dir: 0}"
        << ", stall_torque: 2.0, no_load_speed: 20.0, max_torque: 1.0}]"
        << "\nencoders: [{joint: " << joint << ", ticks_per_rev: 1000}]"
        << "\ninputs: [" << inputs << "]\noutputs: [" << outputs << "]\n";
    return R"(<?xml version="1.0"?>
<sdf version="1.10"><world name="test">
  <physics name="1ms" type="ode"><max_step_size>0.001</max_step_size>
    <real_time_factor>0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <model name="bench">
    <link name="base">
      <visual name="led"><geometry><sphere><radius>0.01</radius></sphere></geometry>
        <material><diffuse>0 1 0 1</diffuse></material></visual>
    </link>
    <joint name="fix" type="fixed"><parent>world</parent><child>base</child></joint>
    <link name=")" + wheel + R"(">
      <inertial><mass>1</mass>
        <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
    </link>
    <joint name="axle" type="revolute">
      <parent>base</parent><child>)" + wheel + R"(</child><axis><xyz>0 0 1</xyz></axis>
    </joint>
    <plugin filename="halzebo-system" name="halzebo::System"><config>)" +
           config + R"(</config></plugin>
  </model>
</world></sdf>)";
}

/// Dünyayı adım adım koşturur, tekerleğin her adımdaki hızını kaydeder.
class Bench {
public:
    explicit Bench(const std::string& sdf) : fixture_(server_config(sdf))
    {
        fixture_
            .OnPreUpdate([this](const gz::sim::UpdateInfo&, gz::sim::EntityComponentManager& ecm) {
                axle_ = ecm.EntityByComponents(gz::sim::components::Name("axle"));
                gz::sim::Joint(axle_).EnableVelocityCheck(ecm);
            })
            .OnPostUpdate(
                [this](const gz::sim::UpdateInfo&, const gz::sim::EntityComponentManager& ecm) {
                    const auto speed = gz::sim::Joint(axle_).Velocity(ecm);
                    speeds.push_back(speed && !speed->empty() ? speed->at(0) : 0.0);
                    const auto led = ecm.ComponentData<gz::sim::components::VisualCmd>(
                        ecm.EntityByComponents(gz::sim::components::Name("led")));
                    glow.push_back(led ? led->material().emissive().g() : 0.0);
                })
            .Finalize();
    }

    void run(int steps) { fixture_.Server()->Run(true, steps, false); }
    void reset() { fixture_.Server()->ResetAll(); }

    std::vector<double> speeds;
    std::vector<double> glow;  ///< `led` görselinin yaydığı yeşil ışık

private:
    static gz::sim::ServerConfig server_config(const std::string& sdf)
    {
        gz::sim::ServerConfig config;
        config.SetSdfString(sdf);
        return config;
    }

    gz::sim::TestFixture fixture_;
    gz::sim::Entity axle_ = gz::sim::kNullEntity;
};

/// `steps` adım koşturur; `resets` kadar kez dünyayı sıfırlayıp aynı adım sayısını yineler.
std::vector<double> run(const std::string& sdf, int steps, int resets = 0)
{
    Bench bench(sdf);
    bench.run(steps);
    for (int i = 0; i < resets; ++i) {
        bench.reset();
        bench.run(steps);
    }
    return bench.speeds;
}

/// IMU'lu uygulamanın tekerleği 10 rad/s'de tuttuğu aralık
void expect_regulated(const std::vector<double>& speeds, std::size_t from, std::size_t to)
{
    ASSERT_LE(to, speeds.size());
    const auto [low, high] = std::minmax_element(
        speeds.begin() + static_cast<long>(from), speeds.begin() + static_cast<long>(to));
    EXPECT_GT(*low, 8.5);
    EXPECT_LT(*high, 11.5);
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

TEST(System, ReportsAPinThatIsNotWired)
{
    testing::internal::CaptureStderr();
    EXPECT_EQ(run(world("axle", 10000, 5), 100), std::vector<double>(100, 0.0));
    const std::string output = testing::internal::GetCapturedStderr();
    EXPECT_NE(output.find("PWM kanalı"), std::string::npos) << output;
}

TEST(System, EveryUnwiredPinIsReportedOnce)
{
    testing::internal::CaptureStderr();
    run(world("axle", 10000, 5, TEST_APP, "", "wheel", ""), 100);
    const std::string output = testing::internal::GetCapturedStderr();
    // Gazebo iletinin parçaları arasına renk kodu koyar: sayı ile metin bitişik aranmaz
    int count = 0;
    for (auto at = output.find("[halzebo]"); at != std::string::npos;
         at = output.find("[halzebo]", at + 1)) {
        ++count;
    }
    EXPECT_EQ(count, 2) << output;
    EXPECT_NE(output.find("PWM kanalı"), std::string::npos) << output;
    EXPECT_NE(output.find("çıkış pini"), std::string::npos) << output;
}

TEST(System, AFreeOutputLightsAVisualAndPublishes)
{
    std::mutex mutex;
    std::vector<bool> published;
    gz::transport::Node node;
    const std::function<void(const gz::msgs::Boolean&)> receive =
        [&](const gz::msgs::Boolean& message) {
            const std::lock_guard lock(mutex);
            published.push_back(message.data());
        };
    ASSERT_TRUE(node.Subscribe("/test/led", receive));
    Bench bench(world("axle", 10000, 0, TEST_APP, "", "wheel",
                      "{pin: 7, visual: led, topic: /test/led}"));
    bench.run(500);
    EXPECT_EQ(bench.glow[200], 1.0);
    EXPECT_EQ(bench.glow[400], 0.0);
    // İletiler başka iş parçacığından gelir
    for (int i = 0; i < 100; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const std::lock_guard lock(mutex);
        if (published.size() >= 2) {
            break;
        }
    }
    const std::lock_guard lock(mutex);
    EXPECT_EQ(published, (std::vector<bool>{true, false}));
}

TEST(System, MissingOutputAndVisualAreReported)
{
    testing::internal::CaptureStderr();
    run(world("axle", 10000, 0, TEST_APP, "", "wheel", ""), 100);
    const std::string output = testing::internal::GetCapturedStderr();
    EXPECT_NE(output.find("outputs"), std::string::npos) << output;

    testing::internal::CaptureStderr();
    run(world("axle", 10000, 0, TEST_APP, "", "wheel", "{pin: 7, visual: lamp}"), 100);
    const std::string visual = testing::internal::GetCapturedStderr();
    EXPECT_NE(visual.find("'lamp' görseli yok. Modeldeki görseller: led"), std::string::npos)
        << visual;
}

TEST(System, ConfigPathIsRelativeToTheModelFile)
{
    std::string sdf = world("axle", 10000);
    const std::string folder = testing::TempDir();
    sdf.replace(sdf.find("<config>" + folder), 8 + folder.size(), "<config>");
    const std::string path = folder + "halzebo_test_world.sdf";
    std::ofstream(path) << sdf;
    gz::sim::ServerConfig config;
    config.SetSdfFile(path);
    testing::internal::CaptureStderr();
    gz::sim::Server server(config);
    server.Run(true, 100, false);
    EXPECT_EQ(testing::internal::GetCapturedStderr().find("[halzebo]"), std::string::npos);
}

TEST(System, UserSensorAndLimitSwitchReachTheApp)
{
    // 20 rad'ı geçince anahtar basılır; tekerlek oraya yaklaşık 2 saniyede varır
    const auto sdf = world("axle", 10000, 0, TEST_SENSOR_APP, "{pin: 1, joint: axle, above: 20.0}");
    const auto speeds = run(sdf, 3000, 1);
    expect_regulated(speeds, 300, 1900);
    EXPECT_NEAR(speeds[2999], 0.0, 0.1);
    // Dünya sıfırlanınca sensörler de baştan bağlanır
    ASSERT_GT(speeds.size(), 5900u);
    expect_regulated(speeds, speeds.size() - 2700, speeds.size() - 1100);
    EXPECT_NEAR(speeds.back(), 0.0, 0.1);
    EXPECT_EQ(speeds, run(sdf, 3000, 1));
}

TEST(System, TopicDrivesAnInputPin)
{
    Bench bench(world("axle", 10000, 0, TEST_SENSOR_APP, "{pin: 1, topic: /test/stop}"));
    gz::transport::Node node;
    auto publisher = node.Advertise<gz::msgs::Boolean>("/test/stop");
    bench.run(500);
    expect_regulated(bench.speeds, 300, 500);
    gz::msgs::Boolean stop;
    stop.set_data(true);
    // İleti başka iş parçacığından gelir; ulaşana dek (en çok 5 s) sürdür
    for (int i = 0; i < 100 && bench.speeds.back() > 0.1; ++i) {
        publisher.Publish(stop);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        bench.run(100);
    }
    EXPECT_NEAR(bench.speeds.back(), 0.0, 0.1);
}

/// world() ile kurulan dünyada eklentinin içine eleman ekler
std::string with_components(std::string sdf, const std::string& components)
{
    return sdf.insert(sdf.find("</config>") + 9, components);
}

TEST(System, ComponentsRunEveryPhysicsStepBeforeTheApp)
{
    testing::internal::CaptureStderr();
    run(with_components(world("axle", 10000, 0, TEST_COMPONENT_APP),
                        "<component type=\"X\"/><component type=\"Y\"/>"), 100);
    // Komponentler yazıldıkları sırayla eklenir, kablolama denetlenir, sonra 10 adımda bir step; ilk adımda komponentler init'ten de önce
    EXPECT_NE(testing::internal::GetCapturedStderr().find(
                  "XYC uis" + std::string(10, 'u') + "s" + std::string(10, 'u') + "s"),
              std::string::npos);
}

TEST(System, ComponentsNeedATypeAndAnArduinoApp)
{
    testing::internal::CaptureStderr();
    run(with_components(world("axle", 10000, 0, TEST_COMPONENT_APP), "<component/>"), 10);
    const std::string untyped = testing::internal::GetCapturedStderr();
    EXPECT_NE(untyped.find("'type' eksik"), std::string::npos) << untyped;

    testing::internal::CaptureStderr();
    run(with_components(world("axle", 10000), "<component type=\"X\"/>"), 10);
    const std::string hal = testing::internal::GetCapturedStderr();
    EXPECT_NE(hal.find("yalnızca Arduino"), std::string::npos) << hal;
}

TEST(System, AFailingComponentStopsTheAppAndGazeboGoesOn)
{
    testing::internal::CaptureStderr();
    // Komponent 200. adımda, türü kendi .so'sunda tanımlı bir istisna atar
    EXPECT_EQ(run(world("axle", 10000, 0, TEST_COMPONENT_APP), 300).size(), 300u);
    const std::string output = testing::internal::GetCapturedStderr();
    EXPECT_NE(output.find("komponent bozuldu"), std::string::npos) << output;
    EXPECT_NE(output.find("MCU uygulaması çalışmıyor"), std::string::npos) << output;
    EXPECT_EQ(output.find("komponent bozuldu"), output.rfind("komponent bozuldu")) << output;
}

TEST(System, MissingSensorLinkIsReported)
{
    testing::internal::CaptureStderr();
    EXPECT_EQ(run(world("axle", 10000, 0, TEST_SENSOR_APP, "", "rotor"), 100),
              std::vector<double>(100, 0.0));
    const std::string output = testing::internal::GetCapturedStderr();
    EXPECT_NE(output.find("'wheel' gövdesi yok"), std::string::npos) << output;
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
    gz::sim::TestFixture fixture(config);
    fixture
        .OnPreUpdate([&](const gz::sim::UpdateInfo&, gz::sim::EntityComponentManager& ecm) {
            const auto model = [&](const char* name) {
                return gz::sim::Model(ecm.EntityByComponents(
                    gz::sim::components::Name(name), gz::sim::components::Model()));
            };
            tilted.update(ecm, model("tilted"));
            falling.update(ecm, model("falling"));
        })
        .Finalize();
    fixture.Server()->Run(true, 100, false);
    EXPECT_NEAR(tilted.read().acceleration.x, 0.0, 0.01);
    EXPECT_NEAR(tilted.read().acceleration.y, 9.8, 0.01);
    EXPECT_NEAR(tilted.read().acceleration.z, 0.0, 0.01);
    EXPECT_NEAR(falling.read().acceleration.z, 0.0, 0.01);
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
