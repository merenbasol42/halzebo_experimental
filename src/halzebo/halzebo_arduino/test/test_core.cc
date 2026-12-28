/// Pinler, saat, kesmeler ve seri port.

#include <cstdint>
#include <string>

#include <gtest/gtest.h>

#include "devices/pins.hpp"
#include "fake_plugin.hpp"

namespace {

TEST(Sketch, StartsAndCanBeLoadedAgain)
{
    for (int i = 0; i < 2; ++i) {
        FakePlugin plugin;
        plugin.start(TEST_SKETCH);
        EXPECT_EQ(plugin.written, "hazir 42\r\n");  // 42: LIBRARIES ile derlenen kitaplıktan
    }
}

TEST(Sketch, MayBeAPlatformIoSourceFolderAndReportsAnUnconnectedPinOnce)
{
    FakePlugin plugin;
    testing::internal::CaptureStderr();
    plugin.start(TEST_CPP_SKETCH);
    plugin.run(120);
    const std::string output = testing::internal::GetCapturedStderr();
    EXPECT_NE(output.find("pin 13: kod kullanıyor, ama pine takılı bir komponent yok"),
              std::string::npos)
        << output;
    EXPECT_EQ(output.find("[halzebo]"), output.rfind("[halzebo]")) << output;
}

/// Kartında LED (13), motor PWM'i (9), enkoder ve buton takılı bench.ino
class Bench : public testing::Test {
protected:
    void SetUp() override
    {
        plugin.components = R"(
            <component type="Recorder"><step>13</step><pwm>9</pwm></component>
            <component type="Encoder"><a>2</a><b>3</b></component>
            <component type="Button"><pin>7</pin></component>)";
        ASSERT_NO_FATAL_FAILURE(plugin.start(TEST_SKETCH));
        record = &plugin.exported<Record>("record");
    }

    FakePlugin plugin;
    Record* record = nullptr;
};

TEST_F(Bench, WaitingLetsTheSimulationRun)
{
    EXPECT_EQ(plugin.ask('d', 60), "sure 50\r\n");
    const auto& led = record->steps;
    ASSERT_EQ(led.size(), 2u);
    EXPECT_TRUE(led[0].level());
    EXPECT_FALSE(led[1].level());
    EXPECT_EQ(led[1].time_us - led[0].time_us, 20000u);
}

TEST_F(Bench, TimeMovesWithinAStep) { EXPECT_EQ(plugin.ask('m', 2), "mikro 1\r\n"); }

TEST_F(Bench, EncoderEdgesReachTheInterrupts)
{
    EXPECT_EQ(plugin.ask('e', 5), "tik 0\r\n");
    plugin.run(10, [&] { record->ticks_to_send = 37; });
    EXPECT_EQ(plugin.ask('e', 5), "tik 370\r\n");
    plugin.run(100, [&] { record->ticks_to_send = -5; });
    EXPECT_EQ(plugin.ask('e', 5), "tik -130\r\n");
}

TEST_F(Bench, DisabledInterruptsArriveLater)
{
    plugin.run(1);
    plugin.to_sketch += 'k';
    plugin.run(1);
    record->ticks_to_send = 9;
    plugin.written.clear();
    plugin.run(20);
    EXPECT_EQ(plugin.written, "kapali 0\r\nacik 9\r\n");
}

TEST_F(Bench, AnInterruptMayReadTheClock)
{
    plugin.run(30);
    record->button = true;
    plugin.run(30);
    record->button = false;  // Yalnızca RISING dinlenir
    EXPECT_EQ(plugin.ask('b', 5), "buton 31\r\n");
}

TEST_F(Bench, WritesPwm)
{
    plugin.ask('p', 10);
    ASSERT_EQ(record->pwm.size(), 3u);
    EXPECT_EQ(record->pwm[0].duty, 0.2);
    EXPECT_EQ(record->pwm[1].duty, 1.0);
    EXPECT_EQ(record->pwm[2].duty, 0.0);
}

TEST_F(Bench, SerialIsAsSlowAsItsBaudRate)
{
    const std::string answer = plugin.ask('s', 120);
    ASSERT_GT(answer.size(), 100u);
    EXPECT_EQ(answer.substr(0, 100), std::string(100, '.'));
    EXPECT_NEAR(std::stoi(answer.substr(106)), 37, 1) << answer;
}

TEST_F(Bench, SerialWritesZero) { EXPECT_EQ(plugin.ask('z', 5), std::string(1, '\0')); }

}  // namespace
