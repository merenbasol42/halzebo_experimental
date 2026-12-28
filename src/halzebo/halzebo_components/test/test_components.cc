/// Hazır komponentler Gazebo'nun içinde, penceresiz: havada dönen tek bir tekerlek (axle) ve ona
/// takılı kart. Karttaki kod bench.ino'dur, seri porttan komut alır.

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/sim/Joint.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/VisualCmd.hh>
#include <gz/transport/Node.hh>

namespace {

const std::string kMotor = R"(<component type="HalzeboMotor">
    <pwm>9</pwm> <dir>8</dir> <joint>axle</joint>
    <stall_torque>2.0</stall_torque> <no_load_speed>20.0</no_load_speed>
    <max_torque>1.0</max_torque></component>)";
const std::string kEncoder = R"(<component type="HalzeboEncoder">
    <a>2</a> <b>3</b> <joint>axle</joint> <ticks_per_rev>1000</ticks_per_rev></component>)";
const std::string kSwitches = R"(
    <component type="HalzeboSwitch"><pin>4</pin> <joint>axle</joint> <above>0.5</above></component>
    <component type="HalzeboSwitch"><pin>6</pin> <joint>axle</joint> <below>0.5</below></component>)";
const std::string kPotentiometer = R"(<component type="HalzeboPotentiometer">
    <pin>14</pin> <joint>axle</joint> <min>-1.0</min> <max>3.0</max></component>)";
const std::string kButton =
    R"(<component type="HalzeboButton"><pin>5</pin> <topic>/test/button</topic></component>)";
const std::string kServo = R"(<component type="HalzeboServo">
    <pin>12</pin> <joint>axle</joint> <min>-1.0</min> <max>1.5</max>
    <stall_torque>1.0</stall_torque> <no_load_speed>5.0</no_load_speed></component>)";
const std::string kUltrasonic = R"(<component type="HalzeboUltrasonic">
    <trig>10</trig> <echo>11</echo> <link>base</link></component>)";
const std::string kLed = R"(<component type="HalzeboLed">
    <pin>13</pin> <visual>led</visual> <topic>/test/led</topic></component>)";
const std::string kL298n = R"(<component type="HalzeboL298n">
    <ena>7</ena> <in1>15</in1> <in2>16</in2> <joint>axle</joint>
    <stall_torque>2.0</stall_torque> <no_load_speed>20.0</no_load_speed></component>)";
const std::string kMcp3008 = R"(<component type="HalzeboMcp3008">
    <cs>17</cs> <channel>0</channel> <joint>axle</joint> <min>-1.0</min> <max>3.0</max></component>)";
const std::string kMpu6050 = R"(<component type="HalzeboMpu6050">
    <address>0x68</address> <link>wheel</link></component>)";
const std::string kAs5600 = R"(<component type="HalzeboAs5600"><joint>axle</joint></component>)";

/// Dünyayı adım adım koşturur, tekerleğin her adımdaki açısını ve hızını kaydeder.
class Bench {
public:
    explicit Bench(const std::string& components, int period_us = 1000)
        : fixture_(server_config(components, period_us))
    {
        fixture_
            .OnPreUpdate([this](const gz::sim::UpdateInfo&, gz::sim::EntityComponentManager& ecm) {
                gz::sim::Joint axle(ecm.EntityByComponents(gz::sim::components::Name("axle")));
                axle.EnableVelocityCheck(ecm);
                axle.EnablePositionCheck(ecm);
                if (start_angle != 0.0 && !placed_) {
                    axle.ResetPosition(ecm, {start_angle});
                }
                placed_ = true;
                if (move_to) {
                    axle.ResetPosition(ecm, {*move_to});
                    move_to.reset();
                }
                if (hold_speed) {
                    axle.SetVelocity(ecm, {*hold_speed});
                }
            })
            .OnPostUpdate([this](const gz::sim::UpdateInfo&,
                                 const gz::sim::EntityComponentManager& ecm) {
                const gz::sim::Joint axle(
                    ecm.EntityByComponents(gz::sim::components::Name("axle")));
                const auto first = [](const std::optional<std::vector<double>>& values) {
                    return values && !values->empty() ? values->at(0) : 0.0;
                };
                angles.push_back(first(axle.Position(ecm)));
                speeds.push_back(first(axle.Velocity(ecm)));
                const auto led = ecm.ComponentData<gz::sim::components::VisualCmd>(
                    ecm.EntityByComponents(gz::sim::components::Name("led")));
                glow.push_back(led ? led->material().emissive().g() : -1.0);
            })
            .Finalize();
        open_serial();
    }

    ~Bench() { close(serial_); }

    void run(int steps) { fixture_.Server()->Run(true, steps, false); }

    /// Dünyayı sıfırlar. Bundan sonra `hold_speed` etkisizdir: Gazebo testin PreUpdate'ini
    /// yeniden kurmaz
    void reset()
    {
        fixture_.Server()->ResetAll();
        run(2);  // Sıfırlama ikinci adımda olur, seri port da yeniden kurulur
        close(serial_);
        open_serial();
    }

    void send(const std::string& commands)
    {
        if (write(serial_, commands.data(), commands.size()) !=
            static_cast<ssize_t>(commands.size())) {
            throw std::runtime_error("seri porta yazılamadı");
        }
    }

    /// Komutu yollar, sketch'in 20 ms içinde yazdığını döndürür
    std::string ask(const std::string& command)
    {
        send(command);
        run(20);
        char text[256];
        const auto size = read(serial_, text, sizeof(text));
        return size > 0 ? std::string(text, static_cast<std::size_t>(size)) : "";
    }

    double start_angle = 0.0;          ///< Tekerleğin ilk fizik adımındaki açısı
    std::optional<double> hold_speed;  ///< Verilirse tekerlek motorsuz, bu hızla döner
    std::optional<double> move_to;     ///< Verilirse tekerlek sonraki adımda bu açıya konur
    std::vector<double> angles;
    std::vector<double> speeds;
    std::vector<double> glow;  ///< `led` görselinin yaydığı yeşil ışık; hiç komut almadıysa -1

private:
    static std::string serial_path() { return testing::TempDir() + "halzebo_components_tty"; }

    void open_serial() { serial_ = open(serial_path().c_str(), O_RDWR | O_NONBLOCK | O_NOCTTY); }

    static gz::sim::ServerConfig server_config(const std::string& components, int period_us)
    {
        gz::sim::ServerConfig config;
        config.SetSdfString(R"(<?xml version="1.0"?>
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
    <link name="wheel">
      <inertial><mass>1</mass>
        <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
    </link>
    <joint name="axle" type="revolute">
      <parent>base</parent><child>wheel</child><axis><xyz>0 0 1</xyz></axis>
    </joint>
    <plugin filename="halzebo-system" name="halzebo::System"><app>)" +
                            std::string(TEST_SKETCH) + "</app><period_us>" +
                            std::to_string(period_us) + "</period_us><serial>" + serial_path() +
                            "</serial>" + components +
                            R"(</plugin>
  </model>
  <model name="wall"><static>true</static><pose>1.05 0 0 0 0 0</pose><link name="link">
    <collision name="c"><geometry><box><size>0.1 1 1</size></box></geometry></collision>
  </link></model>
</world></sdf>)");
        return config;
    }

    gz::sim::TestFixture fixture_;
    int serial_ = -1;
    bool placed_ = false;  ///< Tekerleğe başlangıç açısı verildi
};

/// Bir konudan gelen seviyeler. İletiler başka iş parçacığından gelir.
class Listener {
public:
    explicit Listener(const std::string& topic)
    {
        const std::function<void(const gz::msgs::Boolean&)> receive =
            [this](const gz::msgs::Boolean& message) {
                const std::lock_guard lock(mutex_);
                levels_.push_back(message.data());
            };
        node_.Subscribe(topic, receive);
    }

    /// `count` ileti gelene dek (en çok 5 s) bekler
    std::vector<bool> wait(std::size_t count)
    {
        for (int i = 0; i < 500; ++i) {
            {
                const std::lock_guard lock(mutex_);
                if (levels_.size() >= count) {
                    break;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        const std::lock_guard lock(mutex_);
        return levels_;
    }

private:
    std::mutex mutex_;
    std::vector<bool> levels_;
    gz::transport::Node node_;
};

/// Kurulamayan ya da sonra duran komponentin terminale yazdığı
std::string error_of(const std::string& components, int steps = 5)
{
    testing::internal::CaptureStderr();
    {
        Bench bench(components);
        bench.run(steps);
        EXPECT_EQ(bench.speeds.size(), static_cast<std::size_t>(steps));  // Gazebo açık kaldı
    }
    return testing::internal::GetCapturedStderr();
}

void expect_error(const std::string& components, const std::string& expected)
{
    const std::string output = error_of(components);
    EXPECT_NE(output.find(expected), std::string::npos) << output;
    EXPECT_NE(output.find("MCU uygulaması çalışmıyor"), std::string::npos) << output;
}

/// `text` içindeki tek `from`'u `to` yapar
std::string changed(std::string text, const std::string& from, const std::string& to)
{
    return text.replace(text.find(from), from.size(), to);
}

class Motor : public testing::TestWithParam<int> {};

// 10000: kod 10 fizik adımında bir çalışır, tork yine her adımda verilmelidir
TEST_P(Motor, DrivesBothWaysWithinItsLimitsAndBrakes)
{
    Bench bench(kMotor, GetParam());
    bench.send("f");
    bench.run(1000);
    // Akım sınırındayken ivme sabit: max_torque / atalet = 100 rad/s², her fizik adımında 0,1
    const auto start = static_cast<std::size_t>(
        std::find_if(bench.speeds.begin(), bench.speeds.end(), [](double v) { return v > 0.0; }) -
        bench.speeds.begin());
    ASSERT_LT(start, 25u);
    for (std::size_t i = start; i < start + 90; ++i) {
        EXPECT_NEAR(bench.speeds[i], 0.1 * static_cast<double>(i - start + 1), 0.001);
    }
    // Yüksüz hıza yaklaşır, geçmez
    EXPECT_NEAR(bench.speeds.back(), 20.0, 0.1);
    EXPECT_LE(*std::max_element(bench.speeds.begin(), bench.speeds.end()), 20.0);

    bench.send("0");
    bench.run(1000);
    EXPECT_NEAR(bench.speeds.back(), 0.0, 0.1);  // PWM 0: frenler

    bench.send("r");
    bench.run(1000);
    EXPECT_NEAR(bench.speeds.back(), -20.0, 0.1);

    bench.send("h");
    bench.run(1000);
    EXPECT_NEAR(bench.speeds.back(), 20.0 * 128 / 255, 0.1);
}

INSTANTIATE_TEST_SUITE_P(Periods, Motor, testing::Values(1000, 10000));

TEST(Motor, AppliesANewPwmOnePhysicsStepLater)
{
    Bench bench(kMotor);
    bench.run(10);
    bench.send("f");
    bench.run(3);
    EXPECT_EQ(bench.speeds[10], 0.0);  // Kod PWM'i bu adımda yazdı
    EXPECT_NEAR(bench.speeds[11], 0.1, 0.001);
}

int ticks_at(double angle)
{
    return static_cast<int>(std::floor(angle / (2.0 * M_PI) * 1000));
}

/// Sketch'in saydığı; önce, ilk değişen uç: A 2, B 3, hiçbiri 0
std::string count(int first_edge, int ticks)
{
    return std::to_string(first_edge) + " " + std::to_string(ticks) + " ";
}

class Encoder : public testing::TestWithParam<int> {};

TEST_P(Encoder, CountsEveryTickInBothDirections)
{
    Bench bench(kEncoder, GetParam());
    bench.hold_speed = 30.0;  // adım başına 4,8 tik
    bench.run(500);
    bench.hold_speed = 0.0;
    bench.run(20);
    // Artı yönde A, B'den önce yükselir
    const int forward = ticks_at(bench.angles.back()) - ticks_at(bench.angles.front());
    EXPECT_GT(forward, 2300);
    EXPECT_EQ(bench.ask("t"), count(2, forward));

    bench.hold_speed = -30.0;
    bench.run(1000);
    bench.hold_speed = 0.0;
    bench.run(20);
    const int backward = ticks_at(bench.angles.back()) - ticks_at(bench.angles.front());
    EXPECT_LT(backward, -2300);
    EXPECT_EQ(bench.ask("t"), count(2, backward));
}

INSTANTIATE_TEST_SUITE_P(Periods, Encoder, testing::Values(1000, 10000));

TEST(Encoder, BRisesFirstWhenTurningBackwards)
{
    Bench bench(kEncoder);
    bench.hold_speed = -30.0;
    bench.run(100);
    EXPECT_EQ(bench.ask("t").substr(0, 2), "3 ");
}

TEST(Encoder, TheStartingAngleIsNotMovement)
{
    Bench bench(kEncoder);
    bench.start_angle = 1.0;
    bench.run(100);
    EXPECT_NEAR(bench.angles.front(), 1.0, 1e-6);
    EXPECT_EQ(bench.ask("t"), count(0, 0));
}

TEST(Switch, FollowsTheJointAndInterruptsTheSketch)
{
    Bench bench(kSwitches);
    EXPECT_EQ(bench.ask("s"), "0 1 0 ");
    bench.hold_speed = 1.0;
    bench.run(600);
    EXPECT_EQ(bench.ask("s"), "1 0 1 ");
    bench.hold_speed = -1.0;
    bench.run(300);
    EXPECT_EQ(bench.ask("s"), "0 1 2 ");
}

TEST(Switch, APressShorterThanThePeriodIsNotMissed)
{
    Bench bench(kSwitches, 100000);
    bench.hold_speed = 25.0;
    bench.run(21);  // 0,5 rad'ı 20. adımda geçer
    bench.hold_speed = -25.0;
    bench.run(10);
    bench.hold_speed = 0.0;
    EXPECT_GT(*std::max_element(bench.angles.begin(), bench.angles.end()), 0.5);
    EXPECT_LT(bench.angles.back(), 0.5);
    bench.send("s");
    bench.run(200);
    EXPECT_EQ(bench.ask(""), "0 1 2 ");
}

TEST(Potentiometer, FollowsTheJointAndStopsAtItsEnds)
{
    Bench bench(kPotentiometer);
    EXPECT_EQ(bench.ask("a"), "256 ");  // 0 rad: aralığın dörtte biri
    const auto turn = [&](double speed, int steps) {
        bench.hold_speed = speed;
        bench.run(steps);
        bench.hold_speed = 0.0;
        bench.run(20);
        return bench.ask("a");
    };
    const std::string answer = turn(2.1, 500);
    ASSERT_NEAR(bench.angles.back(), 1.05, 0.01);
    const int expected = static_cast<int>((bench.angles.back() + 1.0) / 4.0 * 1024);
    EXPECT_EQ(answer, std::to_string(expected) + " ");
    EXPECT_EQ(turn(5.0, 1000), "1023 ");
    EXPECT_EQ(turn(-10.0, 1000), "0 ");
}

TEST(Servo, GoesToTheAngleWithinItsSpeedAndLetsGoWhenDetached)
{
    Bench bench(kServo);
    bench.run(100);
    EXPECT_EQ(bench.angles.back(), 0.0);  // Darbe yokken boşta
    bench.send("q");
    bench.run(1000);
    EXPECT_NEAR(bench.angles.back(), 1.5, 0.01);
    EXPECT_LE(*std::max_element(bench.speeds.begin(), bench.speeds.end()), 5.0);
    EXPECT_GT(*std::max_element(bench.speeds.begin(), bench.speeds.end()), 3.0);
    bench.send("w");
    bench.run(1500);
    EXPECT_NEAR(bench.angles.back(), -1.0, 0.01);

    const auto pushed = [&] {
        bench.move_to = 0.3;
        bench.run(1000);
        return bench.angles.back();
    };
    EXPECT_NEAR(pushed(), -1.0, 0.01);  // İtilince geri döner
    bench.send("x");
    bench.run(200);
    EXPECT_NEAR(pushed(), 0.3, 0.01);  // Boştayken dönmez
}

class Ultrasonic : public testing::TestWithParam<int> {};

// Yankı fizik adımından ince ölçülür: 1 mm, 5,8 us'dir
TEST_P(Ultrasonic, EchoLastsAsLongAsTheSoundTravels)
{
    const auto measured = [](const std::string& pose) {
        Bench bench(changed(kUltrasonic, "</link>", "</link><pose>" + pose + "</pose>"), GetParam());
        bench.run(50);
        bench.send("u");
        bench.run(100);
        return std::stod(bench.ask(""));
    };
    EXPECT_NEAR(measured("0 0 0 0 0 0"), 2.0 / 343 * 1e6, 2.0);    // Duvar 1 m ötede
    EXPECT_NEAR(measured("0.9 0 0 0 0 0"), 0.2 / 343 * 1e6, 2.0);
    EXPECT_NEAR(measured("0 0 0 0 0 3.1416"), 38000, 2.0);         // Önü boş
}

INSTANTIATE_TEST_SUITE_P(Periods, Ultrasonic, testing::Values(1000, 10000));

TEST(Button, TheTopicSetsThePin)
{
    Bench bench(kButton);
    gz::transport::Node node;
    auto publisher = node.Advertise<gz::msgs::Boolean>("/test/button");
    EXPECT_EQ(bench.ask("b"), "0 ");
    for (const bool level : {true, false}) {
        gz::msgs::Boolean message;
        message.set_data(level);
        const std::string expected = level ? "1 " : "0 ";
        std::string answer;
        // İleti başka iş parçacığından gelir; ulaşana dek (en çok 5 s) sürdür
        for (int i = 0; i < 100 && answer != expected; ++i) {
            publisher.Publish(message);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            answer = bench.ask("b");
        }
        EXPECT_EQ(answer, expected);
    }
}

TEST(Led, GlowsAndPublishesStartingWithTheFirstLevel)
{
    Listener listener("/test/led");
    Bench bench(kLed);
    bench.run(100);
    EXPECT_EQ(bench.glow.back(), 0.0);  // Açılışta söner
    bench.send("L");
    bench.run(100);
    EXPECT_EQ(bench.glow.back(), 1.0);
    bench.send("l");
    bench.run(100);
    EXPECT_EQ(bench.glow.back(), 0.0);
    EXPECT_EQ(listener.wait(3), (std::vector<bool>{false, true, false}));
}

TEST(Led, ARelayNeedsNoVisual)
{
    Listener listener("/test/led");
    Bench bench(changed(kLed, "<visual>led</visual>", ""));
    bench.send("L");
    bench.run(100);
    EXPECT_EQ(bench.glow.back(), -1.0);
    EXPECT_EQ(listener.wait(2), (std::vector<bool>{false, true}));
}

class L298n : public testing::TestWithParam<int> {};

// Veri sayfası, Şekil 6. 10000: tork yine her fizik adımında verilmelidir
TEST_P(L298n, DrivesCoastsAndBrakes)
{
    // Kablolama model dosyasındadır: IN1 ile IN2 orada yer değiştirince motor ters döner
    const std::string swapped =
        changed(changed(kL298n, "<in1>15", "<in1>16"), "<in2>16", "<in2>15");
    for (const auto& [wiring, direction] : {std::pair{kL298n, 1}, std::pair{swapped, -1}}) {
        Bench bench(wiring, GetParam());
        bench.send("d");
        bench.run(1000);
        const double speed = bench.speeds.back();
        EXPECT_NEAR(speed, direction * 20.0 * 128 / 255, 0.1);  // Yarım gerilim, yarım hız
        bench.send("e");
        bench.run(300);
        EXPECT_NEAR(bench.speeds.back(), speed, 0.01);  // ENA düşük: serbest, hız değişmez
        bench.send("k");
        bench.run(1000);
        EXPECT_NEAR(bench.speeds.back(), 0.0, 0.05);  // IN1 ile IN2 aynı: frenler
    }
}

INSTANTIATE_TEST_SUITE_P(Periods, L298n, testing::Values(1000, 10000));

TEST(Mcp3008, MeasuresThePotentiometerOnItsOwnChannel)
{
    Bench bench(kMcp3008);
    EXPECT_EQ(bench.ask("m"), "256 0 ");  // 0 rad: aralığın dörtte biri; öbür kanal boş
    const auto at = [&](double angle) {
        bench.move_to = angle;
        bench.run(5);
        return bench.ask("m");
    };
    EXPECT_EQ(at(1.05), std::to_string(std::lround(2.05 / 4.0 * 1023)) + " 0 ");
    EXPECT_EQ(at(5.0), "1023 0 ");
    EXPECT_EQ(at(-5.0), "0 0 ");
}

// Sketch çipi internetten indirilmiş, değiştirilmemiş bir kitaplıkla okur
TEST(Mpu6050, AnUnmodifiedLibraryMeasuresTheSpeedAndGravity)
{
    Bench bench(kMpu6050);
    bench.send("g");
    bench.run(3000);
    EXPECT_EQ(bench.ask(""), "0 ");  // Çip bulundu
    for (const double degrees : {90.0, -90.0}) {
        bench.hold_speed = degrees * M_PI / 180.0;
        bench.run(50);
        std::istringstream answer(bench.ask("i"));
        double speed = 0.0;
        double gravity = 0.0;
        answer >> speed >> gravity;
        EXPECT_NEAR(speed / 10, degrees, 0.2);
        EXPECT_NEAR(gravity / 100, 1.0, 0.01);
    }
}

TEST(As5600, ReadsTheAngleWithinOneTurnInBothDirections)
{
    Bench bench(kAs5600);
    // Bir turu aşan ve eksi açılar da 0 ile 4095 arasında okunur
    for (const double angle : {0.5, 3.0, 6.0, 8.0, 20.0, -0.5, -3.0, -8.0, -20.0}) {
        bench.move_to = angle;
        bench.run(5);
        std::istringstream answer(bench.ask("c"));
        int raw = -1;
        int filtered = -1;
        int magnet = -1;
        answer >> raw >> filtered >> magnet;
        const double turns = angle / (2.0 * M_PI);
        EXPECT_NEAR(raw, (turns - std::floor(turns)) * 4096, 1.0) << angle;
        EXPECT_EQ(filtered, raw);
        EXPECT_EQ(magnet, 1);
    }
}

TEST(Components, RestartWithTheWorld)
{
    Bench bench(kMotor + kEncoder + kSwitches + kPotentiometer + kButton + kLed + kUltrasonic);
    for (int i = 0; i < 3; ++i) {
        bench.send("fL");
        bench.run(500);
        EXPECT_GT(bench.speeds.back(), 15.0);
        EXPECT_EQ(bench.glow.back(), 1.0);
        bench.reset();
        bench.run(100);
        EXPECT_EQ(bench.speeds.back(), 0.0);
        EXPECT_EQ(bench.glow.back(), 0.0);
        EXPECT_EQ(bench.ask("t"), count(0, 0));
        bench.send("u");
        bench.run(20);
        EXPECT_NEAR(std::stod(bench.ask("")), 5831.0, 2.0);  // Duvar 1 m ötede
    }
}

TEST(Components, GazeboSurvivesAUsersFailingMotor)
{
    // LED, Gazebo'ya .so'da tanımlı bir nesne bırakmış olur
    const std::string output =
        error_of(kMotor + kLed + "<component type='Motor'><fail_at>50</fail_at></component>", 200);
    EXPECT_NE(output.find("motor yandı"), std::string::npos) << output;
    EXPECT_NE(output.find("MCU uygulaması çalışmıyor"), std::string::npos) << output;
}

TEST(Components, SayWhatIsWrongInTheSdf)
{
    expect_error(changed(kMotor, "<pwm>9</pwm>", ""), "HalzeboMotor: <pwm> eksik");
    expect_error(changed(kMotor, "20.0", "0"), "<no_load_speed> sıfırdan büyük olmalı");
    expect_error(changed(kMotor, "<joint>axle", "<joint>kol"),
                 "modelde 'kol' eklemi yok. Modeldeki eklemler: fix, axle");
    expect_error(changed(kEncoder, "1000", "-1"), "<ticks_per_rev> sıfırdan büyük olmalı");
    expect_error(changed(kEncoder, "<b>3", "<b>2"), "pin 2: iki komponent birden yazıyor");
    expect_error(changed(kSwitches, "<above>0.5</above>", ""), "tam olarak biri yazılmalı");
    expect_error(changed(kSwitches, "<above>", "<below>1</below><above>"),
                 "tam olarak biri yazılmalı");
    expect_error(changed(kPotentiometer, "<min>-1.0", "<min>3.0"), "<min>, <max>'tan küçük olmalı");
    expect_error(changed(kServo, "<max>1.5", "<max>-1.5"), "<min>, <max>'tan küçük olmalı");
    expect_error(changed(kUltrasonic, "<link>base", "<link>govde"), "modelde 'govde' gövdesi yok");
    expect_error(changed(kButton, "<topic>/test/button</topic>", ""), "<topic> eksik");
    expect_error(changed(kL298n, "20.0", "0"), "<no_load_speed> sıfırdan büyük olmalı");
    expect_error(changed(kMcp3008, "<channel>0", "<channel>8"), "<channel> 0 ile 7 arasında olmalı");
    expect_error(changed(kMcp3008, "<min>-1.0", "<min>3.0"), "<min>, <max>'tan küçük olmalı");
    expect_error(changed(kLed, "<visual>led", "<visual>lamba"),
                 "modelde 'lamba' görseli yok. Modeldeki görseller: led");
    expect_error("<component type='HalzeboLed'><pin>13</pin></component>",
                 "<visual> ya da <topic> yazılmalı");
}

}  // namespace
