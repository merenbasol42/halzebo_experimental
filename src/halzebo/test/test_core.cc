/// Eklentinin Gazebo'suz kısımları: motor modeli, yapılandırma, seri port, uygulama yükleme.

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

#include <gtest/gtest.h>

#include "App.hh"
#include "Config.hh"
#include "Motor.hh"
#include "SerialPort.hh"
#include "halzebo/hal.hpp"

namespace {

// HAL arayüzü karta yük bindirmez: sanal işlev tablosu ve üye değişken yok
struct EmptyBoard : halzebo::Hal<EmptyBoard> {};
static_assert(!std::is_polymorphic_v<EmptyBoard> && std::is_empty_v<EmptyBoard>);

const halzebo::MotorSpec kMotor{10.0, 20.0, 6.0};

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

std::string config_error(const std::string& yaml)
{
    const std::string path = testing::TempDir() + "halzebo_test_config.yaml";
    std::ofstream(path) << yaml;
    return error_of([&] { halzebo::load_config(path); });
}

bool contains(const std::string& text, const std::string& part)
{
    return text.find(part) != std::string::npos;
}

TEST(Motor, TorqueFallsWithSpeed)
{
    EXPECT_DOUBLE_EQ(halzebo::motor_torque(kMotor, 0.5, 0.0), 5.0);
    EXPECT_DOUBLE_EQ(halzebo::motor_torque(kMotor, 1.0, 10.0), 5.0);
    EXPECT_DOUBLE_EQ(halzebo::motor_torque(kMotor, 1.0, 20.0), 0.0);
}

TEST(Motor, SaturatesDutyAndTorque)
{
    EXPECT_DOUBLE_EQ(halzebo::motor_torque(kMotor, 1.0, 0.0), 6.0);
    EXPECT_DOUBLE_EQ(halzebo::motor_torque(kMotor, -1.0, 0.0), -6.0);
    EXPECT_DOUBLE_EQ(halzebo::motor_torque(kMotor, 5.0, 15.0),
                     halzebo::motor_torque(kMotor, 1.0, 15.0));
}

TEST(Motor, ZeroOrInvalidDutyBrakes)
{
    EXPECT_LT(halzebo::motor_torque(kMotor, 0.0, 5.0), 0.0);
    EXPECT_DOUBLE_EQ(
        halzebo::motor_torque(kMotor, std::numeric_limits<double>::quiet_NaN(), 0.0), 0.0);
}

TEST(PwmDirDriver, DirectionPinSetsTheSign)
{
    EXPECT_DOUBLE_EQ(halzebo::pwm_dir_duty(0.4, true), 0.4);
    EXPECT_DOUBLE_EQ(halzebo::pwm_dir_duty(0.4, false), -0.4);
    // Eksi PWM yoktur: yönü yalnızca pin belirler
    EXPECT_DOUBLE_EQ(halzebo::pwm_dir_duty(-0.4, true), 0.0);
    EXPECT_DOUBLE_EQ(halzebo::pwm_dir_duty(3.0, false), -1.0);
}

TEST(Encoder, CountsWholeTicksAndWraps)
{
    EXPECT_EQ(halzebo::encoder_ticks(2.0 * M_PI, 1000.0), 1000);
    EXPECT_EQ(halzebo::encoder_ticks(0.0099 * 2.0 * M_PI, 100.0), 0);
    EXPECT_EQ(halzebo::encoder_ticks(-0.001, 100.0), -1);
    // 2^31 tik: sayaç en küçük değere sarar
    EXPECT_EQ(halzebo::encoder_ticks(2.0 * M_PI, 2147483648.0),
              std::numeric_limits<std::int32_t>::min());
}

TEST(Config, ErrorsNameTheProblemAndLine)
{
    const std::string head = "app: x.so\nperiod_us: 1000\n";
    EXPECT_EQ(config_error(head), "");
    EXPECT_TRUE(contains(config_error("app: x.so\n"), "'period_us' eksik"));
    EXPECT_TRUE(contains(config_error(head + "motor: []\n"), "satır 3: bilinmeyen alan 'motor'"));
    EXPECT_TRUE(contains(
        config_error(head + "motors:\n  - {joint: a, driver: {type: pwm_dir, pwm: 0, dir: 0}, "
                            "stall_torque: -1, no_load_speed: 1, max_torque: 1}\n"),
        "satır 4: 'stall_torque' sıfırdan büyük olmalı"));
    EXPECT_TRUE(contains(
        config_error(head + "encoders:\n  - {joint: a, ticks_per_rev: çok}\n"),
        "'ticks_per_rev' okunamadı"));
    EXPECT_NE(config_error(""), "");
    EXPECT_TRUE(contains(error_of([] { halzebo::load_config("/yok.yaml"); }), "açılamadı"));
}

TEST(Config, ChecksTheMotorDriver)
{
    const auto motor = [](const std::string& driver) {
        return "  - {joint: a, " + driver + "stall_torque: 1, no_load_speed: 1, max_torque: 1}\n";
    };
    const std::string head = "app: x.so\nperiod_us: 1000\nmotors:\n";
    const std::string first = head + motor("driver: {type: pwm_dir, pwm: 0, dir: 0}, ");
    EXPECT_EQ(config_error(first + motor("driver: {type: pwm_dir, pwm: 1, dir: 1}, ")), "");
    EXPECT_TRUE(contains(config_error(head + motor("")), "satır 4: 'driver' eksik"));
    EXPECT_TRUE(contains(config_error(head + motor("driver: {type: can}, ")),
                         "bilinmeyen sürücü 'can'"));
    EXPECT_TRUE(contains(config_error(head + motor("driver: {type: pwm_dir, pwm: 256, dir: 0}, ")),
                         "'pwm' 0 ile 255 arasında olmalı"));
    EXPECT_TRUE(contains(config_error(first + motor("driver: {type: pwm_dir, pwm: 0, dir: 1}, ")),
                         "satır 5: 'pwm: 0' zaten kullanılıyor"));
    EXPECT_TRUE(contains(config_error(first + motor("driver: {type: pwm_dir, pwm: 1, dir: 0}, ")),
                         "satır 5: 'dir: 0' zaten kullanılıyor"));
}

TEST(Config, ReadsTheEncoderPins)
{
    const std::string head = "app: x.so\nperiod_us: 1000\nencoders:\n";
    const std::string first = head + "  - {joint: x, ticks_per_rev: 100, a: 2, b: 3}\n";
    EXPECT_EQ(config_error(first + "  - {joint: y, ticks_per_rev: 100}\n"), "");
    const auto config = halzebo::load_config(testing::TempDir() + "halzebo_test_config.yaml");
    ASSERT_EQ(config.encoders.size(), 2u);
    ASSERT_TRUE(config.encoders[0].pins);
    EXPECT_EQ(config.encoders[0].pins->a, 2);
    EXPECT_EQ(config.encoders[0].pins->b, 3);
    EXPECT_FALSE(config.encoders[1].pins);

    EXPECT_TRUE(contains(config_error(head + "  - {joint: x, ticks_per_rev: 100, a: 2}\n"),
                         "satır 4: 'b' eksik"));
    EXPECT_TRUE(contains(config_error(first + "  - {joint: y, ticks_per_rev: 100, a: 4, b: 3}\n"),
                         "satır 5: 'b: 3' zaten kullanılıyor"));
}

TEST(Config, ChecksTheInputs)
{
    const std::string head = "app: x.so\nperiod_us: 1000\ninputs:\n";
    EXPECT_EQ(config_error(head + "  - {pin: 4, joint: lift, above: 0.3}\n"
                                  "  - {pin: 5, joint: lift, below: -0.1}\n"
                                  "  - {pin: 6, topic: /stop}\n"), "");
    EXPECT_TRUE(contains(config_error(head + "  - {pin: 4, joint: lift}\n"), "tam olarak biri"));
    EXPECT_TRUE(contains(config_error(head + "  - {pin: 4, joint: lift, above: 1, below: 2}\n"),
                         "tam olarak biri"));
    EXPECT_TRUE(contains(config_error(head + "  - {pin: 4, topic: /stop, above: 1}\n"),
                         "'topic' varken"));
    EXPECT_TRUE(contains(config_error(head + "  - {pin: 4, joint: lift, above: .nan}\n"),
                         "sonlu bir sayı"));
    // Giriş pini, motorun yön piniyle de çakışamaz
    EXPECT_TRUE(contains(
        config_error("app: x.so\nperiod_us: 1000\nmotors:\n"
                     "  - {joint: a, driver: {type: pwm_dir, pwm: 0, dir: 4}, "
                     "stall_torque: 1, no_load_speed: 1, max_torque: 1}\n"
                     "inputs: [{pin: 4, topic: /stop}]\n"),
        "'pin: 4' zaten kullanılıyor"));
}

TEST(Config, ChecksTheOutputs)
{
    const std::string head = "app: x.so\nperiod_us: 1000\ninputs: [{pin: 4, topic: /stop}]\n";
    EXPECT_EQ(config_error(head + "outputs: [{pin: 1}, {pin: 2, visual: led, topic: /led}]\n"), "");
    EXPECT_TRUE(contains(config_error(head + "outputs: [{pin: 1, led: x}]\n"),
                         "bilinmeyen alan 'led'"));
    EXPECT_TRUE(contains(config_error(head + "outputs: [{pin: 4}]\n"),
                         "'pin: 4' zaten kullanılıyor"));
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
