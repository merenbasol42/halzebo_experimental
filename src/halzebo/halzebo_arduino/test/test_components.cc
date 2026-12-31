/// Kullanıcının pinle çalışan komponentleri: halzebo/board.hpp ve halzebo/component.hpp.

#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "devices/pins.hpp"
#include "fake_plugin.hpp"

namespace {

const char* const kComponents = R"(
    <component type="Recorder"><step>4</step><pwm>5</pwm></component>
    <component type="SecondReader"><step>4</step></component>
    <component type="Encoder"><a>20</a><b>21</b></component>
    <component type="Switch"><pin>22</pin></component>
    <component type="Sensor"><pin>14</pin></component>)";

class Components : public testing::Test {
protected:
    void SetUp() override
    {
        plugin.components = kComponents;
        ASSERT_NO_FATAL_FAILURE(plugin.start(TEST_SKETCH));
        record = &plugin.exported<Record>("record");
        plugin.run(20);
    }

    FakePlugin plugin;
    Record* record = nullptr;
};

TEST_F(Components, EveryShortPulseArrivesInOrderWithItsTime)
{
    plugin.to_sketch += 'p';
    plugin.run(1);
    ASSERT_EQ(record->steps.size(), 100u);  // 50 darbe, tek adımda
    for (std::size_t i = 0; i < 100; ++i) {
        EXPECT_EQ(record->steps[i].level(), i % 2 == 0);
        if (i > 0) {
            EXPECT_EQ(record->steps[i].time_us - record->steps[i - 1].time_us, i % 2 ? 4u : 6u);
        }
    }
    EXPECT_GE(record->steps[0].time_us, 21000u);
    EXPECT_LT(record->steps[99].time_us, 22000u);
    EXPECT_EQ(record->second_reader, 100);
}

TEST_F(Components, ReadThePwmOfAPin)
{
    EXPECT_EQ(plugin.ask('a', 2), "okunan 1\r\n");
    EXPECT_EQ(record->duty, 0.4);
    ASSERT_EQ(record->pwm.size(), 3u);  // Aynı değeri yeniden yazmak değişiklik değildir
    EXPECT_EQ(record->pwm[0].duty, 0.2);
    EXPECT_EQ(record->pwm[1].duty, 1.0);
    EXPECT_EQ(record->pwm[2].duty, 0.4);
}

TEST_F(Components, SeeTheTimeOfThePhysicsStep)
{
    EXPECT_EQ(record->time_us, plugin.time_us);
    plugin.run(1);
    EXPECT_EQ(record->time_us, plugin.time_us);
}

TEST_F(Components, FirstLevelIsThereBeforeSetup)
{
    EXPECT_EQ(plugin.written, "ilk 1\r\nilk 0\r\n");  // İkincisi: ilk update() 0 yazdı
}

/// 'o' komutunun yanıtı
std::string analog(int value, int value_12_bit, int level, int rises)
{
    return "analog " + std::to_string(value) + "\r\n12 bit " + std::to_string(value_12_bit) +
           "\r\nseviye " + std::to_string(level) + "\r\nyukselis " + std::to_string(rises) +
           "\r\n";
}

TEST_F(Components, AnalogReadConvertsTheVoltage)
{
    const auto at = [&](double ratio) {
        record->analog = ratio;
        plugin.run(1);
        return plugin.ask('o', 5);
    };
    EXPECT_EQ(at(0.0), analog(0, 0, 0, 0));
    EXPECT_EQ(at(0.25), analog(256, 1024, 0, 0));
    EXPECT_EQ(at(0.4999), analog(511, 2047, 0, 0));
    EXPECT_EQ(at(0.5), analog(512, 2048, 1, 1));
    EXPECT_EQ(at(0.75), analog(768, 3072, 1, 1));  // Yüksekken değişmesi yeni bir kenar değildir
    EXPECT_EQ(at(1.0), analog(1023, 4095, 1, 1));
    EXPECT_EQ(at(7.0), analog(1023, 4095, 1, 1));
    EXPECT_EQ(at(-7.0), analog(0, 0, 0, 1));
}

TEST_F(Components, AnalogReadOfADigitalPinIsAllOrNothing)
{
    testing::internal::CaptureStderr();
    EXPECT_EQ(plugin.ask('O', 5), "pwm 0\r\nyuksek 1023\r\nanahtar 1023\r\nbos 0\r\n");
    const std::string output = testing::internal::GetCapturedStderr();
    EXPECT_NE(output.find("pin 19: kod kullanıyor"), std::string::npos) << output;
}

TEST_F(Components, AnalogReadTakesTime)
{
    EXPECT_EQ(plugin.ask('s', 10), "sure 5010\r\n");
}

TEST_F(Components, InterruptsSeeEachEdgeAsItHappened)
{
    record->ticks_to_send = 37;
    EXPECT_EQ(plugin.ask('e', 5), "tik 37\r\n");
    plugin.run(100, [&] { record->ticks_to_send = -5; });
    EXPECT_EQ(plugin.ask('e', 5), "tik -463\r\n");
}

TEST_F(Components, EdgesWaitWhileInterruptsAreOff)
{
    plugin.to_sketch += 'k';
    plugin.run(1);
    plugin.written.clear();
    record->ticks_to_send = 9;  // A: 5 kez değişti, artık yüksek
    plugin.run(20);
    EXPECT_EQ(plugin.written, "kapali 0\r\nA 1\r\nacik 9\r\n");
}

TEST_F(Components, TheSketchCannotDriveAComponentsPin)
{
    testing::internal::CaptureStderr();
    EXPECT_EQ(plugin.ask('w', 5), "anahtar 1\r\n");
    const std::string output = testing::internal::GetCapturedStderr();
    EXPECT_NE(output.find("pin 22"), std::string::npos) << output;
    EXPECT_EQ(output.find("[halzebo]"), output.rfind("[halzebo]")) << output;
}

/// Gerçek kartta başka davranacak kod sessiz kalmaz, her pin için bir kez uyarılır
TEST_F(Components, WhatTheBoardCannotDoIsReportedOnce)
{
    const auto warning_of = [&](char command, const std::string& answer) {
        testing::internal::CaptureStderr();
        EXPECT_EQ(plugin.ask(command, 5), answer);
        const std::string output = testing::internal::GetCapturedStderr();
        EXPECT_EQ(output.find("[halzebo]"), output.rfind("[halzebo]")) << output;
        return output;
    };
    const std::string pull_up = warning_of('u', "okunan 0\r\n");
    EXPECT_NE(pull_up.find("pin 5: kod INPUT_PULLUP istedi"), std::string::npos) << pull_up;
    const std::string level = warning_of('l', "");
    EXPECT_NE(level.find("pin 22: LOW seviyesine bağlanan kesme"), std::string::npos) << level;
}

/// Açılışta (ilk adım dahil) ya da sonra atılan hata
std::string error_of(FakePlugin& plugin, const char* sketch)
{
    try {
        plugin.start(sketch);
    } catch (const std::exception& error) {
        return std::string("açılış: ") + error.what();
    }
    try {
        plugin.run(100);
    } catch (const std::exception& error) {
        return error.what();
    }
    return "";
}

/// Bozuk komponentlerle çıkan hata
std::string error_of(const std::string& components)
{
    FakePlugin plugin;
    plugin.components = components;
    return error_of(plugin, TEST_FAULTY);
}

std::string faulty(const std::string& fault)
{
    return "<component type='Faulty'><pin>30</pin><fault>" + fault + "</fault></component>";
}

TEST(ComponentWiring, TheSdfMustBeComplete)
{
    const auto with_pin = [](const std::string& pin) {
        return "<component type='Faulty'>" + pin + "</component>";
    };
    EXPECT_EQ(error_of(with_pin("<pin> 30 </pin>")), "");
    EXPECT_EQ(error_of(with_pin("")), "açılış: Faulty: <pin> eksik");
    EXPECT_EQ(error_of(with_pin("<pin></pin>")), "açılış: Faulty: <pin> okunamadı: ''");
    EXPECT_EQ(error_of(with_pin("<pin>7x</pin>")), "açılış: Faulty: <pin> okunamadı: '7x'");
    EXPECT_EQ(error_of(with_pin("<pin>7.5</pin>")), "açılış: Faulty: <pin> okunamadı: '7.5'");
    EXPECT_EQ(error_of(with_pin("<pin>300</pin>")),
              "açılış: Faulty: pin 300: olamaz; 0 ile 255 arasındadır");
}

TEST(ComponentWiring, TheTypeMustBeDefinedOnce)
{
    EXPECT_EQ(error_of("<component type='L298'/>"),
              "açılış: 'L298' adında bir komponent türü yok. Tanımlı olanlar: Faulty, Twin, Twin");
    EXPECT_EQ(error_of("<component type='Twin'/>"),
              "açılış: 'Twin' adında iki komponent türü tanımlı");
}

TEST(ComponentWiring, RejectsFaultyComponents)
{
    EXPECT_EQ(error_of(faulty("")), "");
    EXPECT_EQ(error_of(faulty("") + faulty("")),
              "açılış: Faulty: pin 30: iki komponent birden yazıyor");
    EXPECT_NE(error_of(faulty("connected_twice")).find("zaten 30 numaralı"), std::string::npos);
    EXPECT_NE(error_of(faulty("late_write")).find("configure() içinde yazmalı"), std::string::npos);
    EXPECT_NE(error_of(faulty("late_connect")).find("configure() içinde takılmalı"),
              std::string::npos);
    EXPECT_NE(error_of(faulty("unconnected")).find("takılmamış"), std::string::npos);
    EXPECT_NE(error_of(faulty("nan")).find("pin 30: komponentin yazdığı oran bir sayı değil"),
              std::string::npos);
    EXPECT_EQ(error_of(faulty("callback")), "haber alırken hata");
}

}  // namespace
