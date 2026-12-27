/// Pinler, saat, kesmeler ve seri port.

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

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

TEST(Sketch, MayBeAPlatformIoSourceFolder)
{
    FakePlugin plugin;
    ASSERT_NO_FATAL_FAILURE(plugin.start(TEST_CPP_SKETCH));
    plugin.run(120);
    ASSERT_EQ(plugin.led.size(), 3u);
    EXPECT_TRUE(plugin.led[0].second);
    EXPECT_FALSE(plugin.led[1].second);
    EXPECT_TRUE(plugin.led[2].second);
}

TEST(Sketch, WaitingLetsTheSimulationRun)
{
    FakePlugin plugin;
    plugin.start(TEST_SKETCH);
    EXPECT_EQ(plugin.ask('d', 60), "sure 50\r\n");
    ASSERT_EQ(plugin.led.size(), 2u);
    EXPECT_TRUE(plugin.led[0].second);
    EXPECT_FALSE(plugin.led[1].second);
    EXPECT_EQ(plugin.led[1].first - plugin.led[0].first, 20000u);
}

TEST(Sketch, TimeMovesWithinAStep)
{
    FakePlugin plugin;
    plugin.start(TEST_SKETCH);
    EXPECT_EQ(plugin.ask('m', 2), "mikro 1\r\n");
}

TEST(Sketch, EncoderEdgesReachTheInterrupts)
{
    FakePlugin plugin;
    plugin.ticks = -1234;  // Açılıştaki konum sayılmaz
    plugin.start(TEST_SKETCH);
    EXPECT_EQ(plugin.ask('e', 5), "tik 0\r\n");
    plugin.run(10, [&] { plugin.ticks += 37; });
    EXPECT_EQ(plugin.ask('e', 5), "tik 370\r\n");
    plugin.run(100, [&] { plugin.ticks -= 5; });
    EXPECT_EQ(plugin.ask('e', 5), "tik -130\r\n");
}

TEST(Sketch, EncoderCounterMayWrap)
{
    FakePlugin plugin;
    plugin.ticks = INT32_MAX - 2;
    plugin.start(TEST_SKETCH);
    plugin.ticks = INT32_MIN + 2;
    EXPECT_EQ(plugin.ask('e', 5), "tik 5\r\n");
}

TEST(Sketch, DisabledInterruptsArriveLater)
{
    FakePlugin plugin;
    plugin.start(TEST_SKETCH);
    plugin.run(1);
    plugin.to_sketch += 'k';
    plugin.run(1);
    plugin.ticks = 9;
    plugin.written.clear();
    plugin.run(20);
    EXPECT_EQ(plugin.written, "kapali 0\r\nacik 9\r\n");
}

TEST(Sketch, AnInterruptMayReadTheClock)
{
    FakePlugin plugin;
    plugin.start(TEST_SKETCH);
    plugin.run(30);
    plugin.button = true;
    plugin.run(30);
    plugin.button = false;  // Yalnızca RISING dinlenir
    EXPECT_EQ(plugin.ask('b', 5), "buton 31\r\n");
}

TEST(Sketch, WritesPwmAndPlainPins)
{
    FakePlugin plugin;
    plugin.start(TEST_SKETCH);
    plugin.ask('p', 10);
    EXPECT_EQ(plugin.duties, (std::vector<float>{0.2f, 1.0f, 0.0f}));
    ASSERT_EQ(plugin.led.size(), 1u);
    EXPECT_TRUE(plugin.led[0].second);
}

TEST(Sketch, SerialIsAsSlowAsItsBaudRate)
{
    FakePlugin plugin;
    plugin.start(TEST_SKETCH);
    const std::string answer = plugin.ask('s', 120);
    ASSERT_GT(answer.size(), 100u);
    EXPECT_EQ(answer.substr(0, 100), std::string(100, '.'));
    EXPECT_NEAR(std::stoi(answer.substr(106)), 37, 1) << answer;
}

/// Kablolama hatasını döndürür
std::string wiring_error(FakePlugin& plugin)
{
    try {
        plugin.start(TEST_SKETCH);
    } catch (const std::runtime_error& error) {
        return error.what();
    }
    return "";
}

TEST(Sketch, SerialWritesZero)
{
    FakePlugin plugin;
    ASSERT_NO_FATAL_FAILURE(plugin.start(TEST_SKETCH));
    EXPECT_EQ(plugin.ask('z', 5), std::string(1, '\0'));
}

TEST(Sketch, RejectsImpossibleWiring)
{
    {
        FakePlugin plugin;
        plugin.encoder_pins = {{0, 0}};  // YAML'da a ve b yok
        EXPECT_NE(wiring_error(plugin).find("'a' ve 'b' yazılmalı"), std::string::npos);
    }
    {
        FakePlugin plugin;
        plugin.uses[9] = HALZEBO_PIN_PWM | HALZEBO_PIN_OUTPUT;
        EXPECT_NE(wiring_error(plugin).find("pin 9"), std::string::npos);
    }
    FakePlugin plugin;
    plugin.encoder_pins = {{2, 9}};
    EXPECT_NE(wiring_error(plugin).find("pin 9"), std::string::npos);
}

}  // namespace
