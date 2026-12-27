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
    <component type="Switch"><pin>22</pin></component>)";

class Components : public testing::Test {
protected:
    void SetUp() override
    {
        plugin.uses.clear();
        plugin.encoder_pins.clear();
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
    EXPECT_EQ(plugin.written, "ilk 1\r\n");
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
    plugin.uses.clear();
    plugin.encoder_pins.clear();
    plugin.components = components;
    return error_of(plugin, TEST_FAULTY);
}

std::string faulty(const std::string& fault)
{
    return "<component type='Faulty'><pin>30</pin><fault>" + fault + "</fault></component>";
}

TEST(ComponentWiring, RejectsAPinThatIsAlsoInTheYaml)
{
    const std::string expected = "hem halzebo.yaml'da hem bir <component>'te";
    {
        FakePlugin plugin;
        plugin.components = kComponents;
        plugin.uses[4] = HALZEBO_PIN_OUTPUT;
        EXPECT_NE(error_of(plugin, TEST_SKETCH).find("açılış: pin 4 " + expected),
                  std::string::npos);
    }
    FakePlugin plugin;
    plugin.components = kComponents;
    plugin.encoder_pins = {{20, 21}};
    EXPECT_NE(error_of(plugin, TEST_SKETCH).find("açılış: pin 20 " + expected), std::string::npos);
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
    EXPECT_EQ(error_of(faulty("callback")), "haber alırken hata");
}

}  // namespace
