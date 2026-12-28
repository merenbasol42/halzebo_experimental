/// Wire ve ona takılan komponentler.

#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "fake_plugin.hpp"

namespace {

std::string component(const std::string& type, const std::string& address)
{
    return "<component type='" + type + "'><address>" + address + "</address></component>";
}

class I2c : public testing::Test {
protected:
    void SetUp() override
    {
        plugin.components = component("Chip", "0x48") + component("Echo", "80");  // 0x50
        ASSERT_NO_FATAL_FAILURE(plugin.start(TEST_SKETCH));
        plugin.run(20);
    }

    /// Sketch'in yanıtı; stderr'e yazılanlar `warnings`'te birikir
    std::string ask(char command)
    {
        testing::internal::CaptureStderr();
        const std::string answer = plugin.ask(command, 20);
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

TEST_F(I2c, NeedsBegin) { EXPECT_EQ(plugin.written, "hatsiz 4\r\n"); }

TEST_F(I2c, ReadsConsecutiveRegisters)
{
    // Ölçüm 16 bite sığmayınca en küçük değerde kalır, artıya dönmez
    EXPECT_EQ(ask('r'), "istenen 3\r\nkimlik 179\r\ndeger -32768\r\nbitti -1\r\n");
    EXPECT_EQ(warnings, "");
}

TEST_F(I2c, WritesConsecutiveRegisters)
{
    EXPECT_EQ(ask('w'), "yazma 0\r\nilk 7\r\nikinci 8\r\n");
}

TEST_F(I2c, RegistersMayActWhenWrittenOrRead)
{
    ask('w');
    EXPECT_EQ(ask('x'), "sifir 0\r\nbayrak 1\r\nbayrak 0\r\n");
}

TEST_F(I2c, UnknownRegisterIsReportedOnce)
{
    EXPECT_EQ(ask('u'), "bos 0\r\nbos 0\r\n");
    EXPECT_NE(warnings.find("0x48: kod 0x77 yazmacını okudu"), std::string::npos) << warnings;
    EXPECT_EQ(warning_count(), 1);
}

TEST_F(I2c, DeviceMayHandleRawBytes)
{
    EXPECT_EQ(ask('e'), "yazma 0\r\nabc\r\nret 3\r\n");
}

TEST_F(I2c, MissingDeviceIsReportedOnce)
{
    EXPECT_EQ(ask('n'), "yok 2\r\nyok 2\r\nistenen 0\r\n");
    EXPECT_NE(warnings.find("0x10 adresinde komponent yok (takılı olanlar: 0x48, 0x50)"),
              std::string::npos) << warnings;
    EXPECT_EQ(warning_count(), 1);
}

TEST_F(I2c, ComponentErrorsStopTheSketch)
{
    try {
        ask('!');
        FAIL() << "hata atılmadı";
    } catch (const std::runtime_error& error) {
        testing::internal::GetCapturedStderr();
        EXPECT_STREQ(error.what(), "yankı bozuldu");
    }
}

TEST_F(I2c, CarriesAtMost32Bytes) { EXPECT_EQ(ask('o'), "tasma 1\r\nistenen 32\r\n"); }

TEST_F(I2c, TransferTakesAsLongAsItsBits)
{
    EXPECT_EQ(ask('t'), "sure 1380\r\n");  // 1370 us hat, 10 us saati okumak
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

TEST(I2cWiring, RejectsImpossibleAddresses)
{
    EXPECT_EQ(wiring_error(component("Chip", "0x50") + component("Echo", "0x50")),
              "Echo: I2C adresi 0x50 iki komponente verilmiş");
    EXPECT_NE(wiring_error(component("Chip", "0xD0")).find("Chip: I2C adresi 0xD0 olamaz"),
              std::string::npos);
    EXPECT_EQ(wiring_error(component("Chip", "0x4G")), "Chip: <address> okunamadı: '0x4G'");
}

}  // namespace
