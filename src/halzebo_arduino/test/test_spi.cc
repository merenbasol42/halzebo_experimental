/// SPI ve ona takılan komponentler.

#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "fake_plugin.hpp"

namespace {

const std::string kSensor = "<component type='Sensor'><cs>10</cs></component>";
const std::string kDelay = "<component type='Delay'><cs>11</cs></component>";

class Spi : public testing::Test {
protected:
    void SetUp() override
    {
        plugin.components = kSensor + kDelay;
        ASSERT_NO_FATAL_FAILURE(plugin.start(TEST_SKETCH));
        plugin.run(20);
        warnings.clear();
    }

    /// Sketch'in yanıtı; stderr'e yazılanlar `warnings`'te birikir
    std::string ask(char command, int milliseconds = 20)
    {
        testing::internal::CaptureStderr();
        const std::string answer = plugin.ask(command, milliseconds);
        warnings += testing::internal::GetCapturedStderr();
        return answer;
    }

    int warning_count() const
    {
        int count = 0;
        for (auto at = warnings.find("[halzebo]"); at != std::string::npos;
             at = warnings.find("[halzebo]", at + 1)) {
            ++count;
        }
        return count;
    }

    FakePlugin plugin;
    std::string warnings;
};

TEST_F(Spi, NeedsBegin)
{
    EXPECT_EQ(ask('h'), "hatsiz 255\r\n");
    EXPECT_NE(warnings.find("SPI.begin()"), std::string::npos) << warnings;
    ask('i');
    EXPECT_EQ(ask('r'), "kimlik 179\r\n");
    EXPECT_EQ(warning_count(), 1) << warnings;
}

class BegunSpi : public Spi {
protected:
    void SetUp() override
    {
        ASSERT_NO_FATAL_FAILURE(Spi::SetUp());
        ask('i');
    }
};

TEST_F(BegunSpi, WritesAndReadsConsecutiveRegisters)
{
    EXPECT_EQ(ask('w'), "ilk 7\r\nikinci 8\r\n");
    EXPECT_EQ(warnings, "");
}

TEST_F(BegunSpi, RegistersMayActWhenWrittenOrRead)
{
    ask('w');
    EXPECT_EQ(ask('x'), "sifir 0\r\nbayrak 1\r\nbayrak 0\r\n");
}

TEST_F(BegunSpi, UnknownRegisterIsReportedOnce)
{
    EXPECT_EQ(ask('u'), "bos 0\r\nbos 0\r\n");
    EXPECT_NE(warnings.find("CS pini 10: kod 0x77 yazmacını okudu"), std::string::npos) << warnings;
    EXPECT_EQ(warning_count(), 1);
}

TEST_F(BegunSpi, OneConversationReadsOneMeasurement)
{
    EXPECT_EQ(ask('s', 40), "fark 0\r\nyeni 1\r\n");
}

TEST_F(BegunSpi, ComponentMayHandleRawBytes)
{
    EXPECT_EQ(ask('e'), "ikinci 5\r\nucuncu 6\r\nuzunluk 3\r\n");
    EXPECT_EQ(ask('6'), "onalti 4660\r\n");  // 0x1234
    EXPECT_EQ(warnings, "");
}

TEST_F(BegunSpi, BitOrderIsReal) { EXPECT_EQ(ask('l'), "ters 205\r\n"); }  // 0xB3'ün tersi 0xCD

TEST_F(BegunSpi, WrongModeIsReportedOnce)
{
    EXPECT_EQ(ask('m'), "mod 255\r\nmod 255\r\n");
    EXPECT_NE(warnings.find("CS pini 11'deki komponent SPI_MODE0 ile konuşmuyor"),
              std::string::npos) << warnings;
    EXPECT_EQ(warning_count(), 1);
}

TEST_F(BegunSpi, TalkingToNobodyIsReportedOnce)
{
    EXPECT_EQ(ask('n'), "bos 255\r\nbos 255\r\n");
    EXPECT_NE(warnings.find("takılı olanlar: CS pini 10, 11"), std::string::npos) << warnings;
    EXPECT_EQ(warning_count(), 1);
}

TEST_F(BegunSpi, SelectingTwoIsReported)
{
    ask('b');
    EXPECT_NE(warnings.find("birden çok komponent"), std::string::npos) << warnings;
}

TEST_F(BegunSpi, TransferTakesAsLongAsItsBits)
{
    EXPECT_EQ(ask('t'), "sure 810\r\n");  // 800 us hat, 10 us saati okumak
}

TEST_F(BegunSpi, ComponentErrorsStopTheSketch)
{
    try {
        ask('!');
        FAIL() << "hata atılmadı";
    } catch (const std::runtime_error& error) {
        testing::internal::GetCapturedStderr();
        EXPECT_STREQ(error.what(), "gecikme bozuldu");
    }
}

std::string wiring_error(const std::string& components)
{
    FakePlugin plugin;
    plugin.components = components;
    try {
        plugin.start(TEST_SKETCH);
    } catch (const std::runtime_error& error) {
        return error.what();
    }
    return "";
}

TEST(SpiWiring, RejectsImpossibleOnes)
{
    EXPECT_EQ(wiring_error(kSensor + "<component type='Delay'><cs>10</cs></component>"),
              "Delay: CS pini 10 iki SPI komponentine verilmiş");
    EXPECT_EQ(wiring_error("<component type='Delay'><cs>11</cs><mode>4</mode></component>"),
              "Delay: SPI modu 4 olamaz; 0 ile 3 arasındadır");
}

}  // namespace
