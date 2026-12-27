/// Zamanı ölçülen pinler: pulseIn, Pin::write_at, shiftIn, shiftOut, tone ve Servo.

#include <cstdint>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "devices/pins.hpp"
#include "fake_plugin.hpp"

namespace {

class Pulses : public testing::Test {
protected:
    void SetUp() override { start(1234); }

    void start(int echo_us)
    {
        plugin.components = R"(
            <component type="Recorder"><step>4</step><pwm>5</pwm></component>
            <component type="ShiftRegister"><in>8</in><out>9</out><clock>10</clock></component>
            <component type="Echo"><trig>6</trig><echo>7</echo><width>)" +
                            std::to_string(echo_us) + "</width></component>";
        ASSERT_NO_FATAL_FAILURE(plugin.start(TEST_SKETCH));
        record = &plugin.exported<Record>("record");
    }

    /// Ardışık iki değişim arasındaki süreler
    std::vector<std::uint64_t> gaps() const
    {
        std::vector<std::uint64_t> result;
        for (std::size_t i = 1; i < record->steps.size(); ++i) {
            result.push_back(record->steps[i].time_us - record->steps[i - 1].time_us);
        }
        return result;
    }

    FakePlugin plugin;
    Record* record = nullptr;
};

TEST_F(Pulses, PulseInMeasuresToTheMicrosecond)
{
    for (int i = 0; i < 7; ++i) {  // Adımın her yerinde aynı
        EXPECT_EQ(plugin.ask('p', 5), "darbe 1234\r\n");
    }
    EXPECT_EQ(plugin.ask('l', 10), "ara 250\r\n");
}

TEST_F(Pulses, PulseInGivesUpAfterTheTimeout)
{
    EXPECT_EQ(plugin.ask('y', 10), "yok 0\r\nsure 5010\r\n");
    EXPECT_EQ(plugin.ask('u', 10), "yarim 0\r\n");
}

TEST_F(Pulses, AnInterruptComesAtTheTimeOfItsEdge)
{
    EXPECT_EQ(plugin.ask('i', 10), "kesme 1234\r\n");
}

TEST_F(Pulses, ShiftsBothWaysInBothOrders)
{
    EXPECT_EQ(plugin.ask('s', 5), "msb 177\r\nlsb 141\r\nters 141\r\n");  // 0xB1, tersi 0x8D
}

TEST_F(Pulses, ToneIsASquareWaveOnOnePinAndEndsByItself)
{
    plugin.ask('t', 30);
    ASSERT_EQ(record->steps.size(), 10u);
    EXPECT_EQ(gaps(), std::vector<std::uint64_t>(9, 500));
    EXPECT_FALSE(record->steps.back().level());
    EXPECT_TRUE(record->pwm.empty());
}

TEST_F(Pulses, ToneKeepsItsFrequencyUntilNoTone)
{
    plugin.ask('n', 160);
    EXPECT_EQ(record->steps.size(), 84u);  // 440 Hz, 95 ms: 42 darbe
    const auto lasted = record->steps[82].time_us - record->steps[0].time_us;
    EXPECT_NEAR(static_cast<double>(lasted), 41e6 / 440, 1.0);  // Yuvarlama birikmez
    EXPECT_EQ(record->pwm.size(), 6u);  // Susunca öbür pin çalabilir
}

TEST_F(Pulses, ServoSendsItsAngleEvery20Milliseconds)
{
    EXPECT_EQ(plugin.ask('v', 200),
              "ilk 1500\r\naci 90\r\nmikro 1000\r\nen cok 180\r\ntakili 0\r\n");
    // 0, 20, 40 ms: 544; 60, 80 ms: 1472; 100 ms: 2400. detach() 120. ms'dekini yarıda kesmez
    const std::vector<std::uint64_t> expected = {544,   19456, 544,   19456, 544, 19456,
                                                 1472,  18528, 1472,  18528, 2400, 17600, 2400};
    EXPECT_EQ(gaps(), expected);
    EXPECT_FALSE(record->steps.back().level());
}

TEST_F(Pulses, AvrDelaysTakeTheirTime) { EXPECT_EQ(plugin.ask('d', 5), "sure 2010\r\n"); }

TEST_F(Pulses, TheSketchCannotDriveAComponentsPin)
{
    testing::internal::CaptureStderr();
    EXPECT_EQ(plugin.ask('w', 5), "bos 0\r\n");
    const std::string output = testing::internal::GetCapturedStderr();
    EXPECT_NE(output.find("pin 7: kod tone çağırdı"), std::string::npos) << output;
}

}  // namespace
