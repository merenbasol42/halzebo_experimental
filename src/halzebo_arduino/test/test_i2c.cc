/// Wire ve simüle I2C aygıtları.

#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "fake_plugin.hpp"

namespace {

class I2c : public testing::Test {
protected:
    void SetUp() override
    {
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
    EXPECT_NE(warnings.find("0x48: sketch 0x77 yazmacını okudu"), std::string::npos) << warnings;
    EXPECT_EQ(warning_count(), 1);
}

TEST_F(I2c, DeviceMayHandleRawBytes)
{
    EXPECT_EQ(ask('e'), "yazma 0\r\nabc\r\nret 3\r\n");
}

TEST_F(I2c, MissingDeviceIsReportedOnce)
{
    EXPECT_EQ(ask('n'), "yok 2\r\nyok 2\r\nistenen 0\r\n");
    EXPECT_NE(warnings.find("0x10 adresinde aygıt yok (takılı olanlar: 0x48, 0x50)"),
              std::string::npos) << warnings;
    EXPECT_EQ(warning_count(), 1);
}

TEST_F(I2c, SpiIsAnEmptyBus)
{
    EXPECT_EQ(ask('s'), "bos 255\r\nbos 255\r\n");
    EXPECT_NE(warnings.find("SPI"), std::string::npos);
    EXPECT_EQ(warning_count(), 1);
}

TEST_F(I2c, CarriesAtMost32Bytes) { EXPECT_EQ(ask('o'), "tasma 1\r\nistenen 32\r\n"); }

TEST_F(I2c, TransferTakesAsLongAsItsBits)
{
    EXPECT_EQ(ask('t'), "sure 1380\r\n");  // 1370 us hat, 10 us saati okumak
}

std::string wiring_error(const char* sketch)
{
    FakePlugin plugin;
    try {
        plugin.start(sketch);
    } catch (const std::runtime_error& error) {
        return error.what();
    }
    return "";
}

TEST(I2cWiring, RejectsImpossibleAddresses)
{
    EXPECT_EQ(wiring_error(TEST_CLASH), "I2C adresi 0x50 iki aygıta verilmiş");
    EXPECT_NE(wiring_error(TEST_WRONG).find("0xD0 olamaz"), std::string::npos);
}

}  // namespace
