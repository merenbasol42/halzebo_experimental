/// Eklentinin Gazebo'suz kısımları: seri port, uygulama yükleme.

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "App.hh"
#include "SerialPort.hh"

namespace {

/// Hata iletisini döndürür; hata çıkmazsa boş.
template <typename Function>
std::string error_of(Function function)
{
    try {
        function();
    } catch (const std::runtime_error& error) {
        return error.what();
    }
    return "";
}

bool contains(const std::string& text, const std::string& part)
{
    return text.find(part) != std::string::npos;
}

TEST(SerialPort, CarriesRawBytesBothWays)
{
    const std::string link = testing::TempDir() + "halzebo_test_port";
    const std::uint8_t sent[] = {0x00, 0x0A, 0x0D, 0x03, 0xFF};  // satır sonu, Ctrl+C...
    std::uint8_t received[16];
    {
        halzebo::SerialPort port(link);
        EXPECT_EQ(port.read(received, sizeof(received)), 0u);  // kimse yokken beklemez

        const int edge = open(link.c_str(), O_RDWR | O_NOCTTY);
        ASSERT_GE(edge, 0);
        pollfd wait{edge, POLLIN, 0};
        ASSERT_EQ(port.write(sent, sizeof(sent)), sizeof(sent));
        ASSERT_EQ(poll(&wait, 1, 1000), 1);
        ASSERT_EQ(read(edge, received, sizeof(received)), static_cast<ssize_t>(sizeof(sent)));
        EXPECT_EQ(std::string(received, received + sizeof(sent)),
                  std::string(sent, sent + sizeof(sent)));

        ASSERT_EQ(write(edge, sent, sizeof(sent)), static_cast<ssize_t>(sizeof(sent)));
        std::size_t count = 0;
        for (int i = 0; i < 1000 && count < sizeof(sent); ++i) {
            count += port.read(received + count, sizeof(received) - count);
            usleep(1000);
        }
        EXPECT_EQ(std::string(received, received + count), std::string(sent, sent + sizeof(sent)));
        close(edge);

        // Karşıda okuyan yokken tampon dolar ama yazan beklemez
        for (int i = 0; i < 10000; ++i) {
            port.write(sent, sizeof(sent));
        }
    }
    EXPECT_FALSE(std::filesystem::is_symlink(link));
}

TEST(App, ExplainsWhyItCannotLoad)
{
    const halzebo_host_t host{};
    EXPECT_TRUE(contains(error_of([&] { halzebo::App("yok.so", host); }), "yüklenemedi"));
    EXPECT_TRUE(contains(error_of([&] { halzebo::App("libm.so.6", host); }), "zaten çalışıyor"));

    const halzebo::App first(TEST_APP, host);
    EXPECT_TRUE(contains(error_of([&] { halzebo::App(TEST_APP, host); }), "zaten çalışıyor"));
}

}  // namespace
