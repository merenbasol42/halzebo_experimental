/// Sketch'i Gazebo'suz çalıştırır: eklentinin yerinde, adımları elle ilerleten bir sahtesi var.

#include <dlfcn.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "halzebo/host.h"

namespace {

constexpr std::uint32_t kPeriodUs = 1000;

class FakePlugin {
public:
    FakePlugin() = default;
    FakePlugin(const FakePlugin&) = delete;
    FakePlugin& operator=(const FakePlugin&) = delete;

    ~FakePlugin()
    {
        if (library_) {
            dlclose(library_);
        }
    }

    /// Eklenti gibi: yükler, kablolamayı denetletir, ilk adımda init ve step çağırır
    void start(const char* sketch = TEST_SKETCH)
    {
        ASSERT_FALSE(dlopen(sketch, RTLD_LAZY | RTLD_NOLOAD)) << "önceki sketch bellekte kalmış";
        library_ = dlopen(sketch, RTLD_NOW | RTLD_LOCAL);
        ASSERT_TRUE(library_) << dlerror();
        const auto bind = reinterpret_cast<halzebo_bind_t>(dlsym(library_, HALZEBO_BIND_SYMBOL));
        ASSERT_TRUE(bind);
        const halzebo_host_t host = table();
        app_ = bind(&host);
        app_.update(nullptr, 0);
        app_.init();
        app_.step();
    }

    void run(int milliseconds, const std::function<void()>& each = [] {})
    {
        for (int i = 0; i < milliseconds; ++i) {
            time_us += kPeriodUs;
            each();
            app_.update(nullptr, 0);
            app_.step();
        }
    }

    /// Komutu yollar, `milliseconds` boyunca çalıştırır, sketch'in o sırada yazdıklarını döndürür
    std::string ask(char command, int milliseconds, const std::function<void()>& each = [] {})
    {
        written.clear();
        to_sketch += command;
        run(milliseconds, each);
        return written;
    }

    std::map<int, int> uses{{9, HALZEBO_PIN_PWM}, {8, HALZEBO_PIN_OUTPUT},
                            {13, HALZEBO_PIN_OUTPUT}, {7, HALZEBO_PIN_INPUT}};
    std::vector<std::pair<int, int>> encoder_pins{{2, 3}};
    std::uint32_t time_us = 0;
    std::int32_t ticks = 0;
    bool button = false;
    std::vector<float> duties;
    std::vector<std::pair<std::uint32_t, bool>> led;  ///< Yazıldığı an ve seviye
    std::string to_sketch;
    std::string written;

private:
    halzebo_host_t table()
    {
        halzebo_host_t host{};
        host.context = this;
        host.period_us = kPeriodUs;
        host.pwm_write = [](void* self, std::uint8_t channel, float duty) {
            EXPECT_EQ(channel, 9);
            static_cast<FakePlugin*>(self)->duties.push_back(duty);
        };
        host.gpio_write = [](void* self, std::uint8_t pin, bool level) {
            EXPECT_EQ(pin, 13);
            auto& plugin = *static_cast<FakePlugin*>(self);
            plugin.led.emplace_back(plugin.time_us, level);
        };
        host.gpio_read = [](void* self, std::uint8_t pin) {
            EXPECT_EQ(pin, 7);
            return static_cast<FakePlugin*>(self)->button;
        };
        host.encoder_ticks = [](void* self, std::uint8_t) {
            return static_cast<FakePlugin*>(self)->ticks;
        };
        host.time_us = [](void* self) { return static_cast<FakePlugin*>(self)->time_us; };
        host.serial_read = [](void* self, std::uint8_t* data, std::size_t size) {
            auto& bytes = static_cast<FakePlugin*>(self)->to_sketch;
            size = std::min(size, bytes.size());
            std::memcpy(data, bytes.data(), size);
            bytes.erase(0, size);
            return size;
        };
        host.serial_write = [](void* self, const std::uint8_t* data, std::size_t size) {
            static_cast<FakePlugin*>(self)->written.append(data, data + size);
            return size;
        };
        host.pin_uses = [](void* self, std::uint8_t pin) {
            const auto& uses = static_cast<FakePlugin*>(self)->uses;
            const auto found = uses.find(pin);
            return static_cast<std::uint8_t>(found == uses.end() ? 0 : found->second);
        };
        host.encoder_pins = [](void* self, std::uint8_t id, std::uint8_t* a, std::uint8_t* b) {
            const auto& pins = static_cast<FakePlugin*>(self)->encoder_pins;
            if (id >= pins.size()) {
                return false;
            }
            *a = static_cast<std::uint8_t>(pins[id].first);
            *b = static_cast<std::uint8_t>(pins[id].second);
            return true;
        };
        return host;
    }

    void* library_ = nullptr;
    halzebo_app_t app_{};
};

TEST(Sketch, StartsAndCanBeLoadedAgain)
{
    for (int i = 0; i < 2; ++i) {
        FakePlugin plugin;
        plugin.start();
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
    plugin.start();
    EXPECT_EQ(plugin.ask('d', 60), "sure 50\r\n");
    ASSERT_EQ(plugin.led.size(), 2u);
    EXPECT_TRUE(plugin.led[0].second);
    EXPECT_FALSE(plugin.led[1].second);
    EXPECT_EQ(plugin.led[1].first - plugin.led[0].first, 20000u);
}

TEST(Sketch, TimeMovesWithinAStep)
{
    FakePlugin plugin;
    plugin.start();
    EXPECT_EQ(plugin.ask('m', 2), "mikro 1\r\n");
}

TEST(Sketch, EncoderEdgesReachTheInterrupts)
{
    FakePlugin plugin;
    plugin.ticks = -1234;  // Açılıştaki konum sayılmaz
    plugin.start();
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
    plugin.start();
    plugin.ticks = INT32_MIN + 2;
    EXPECT_EQ(plugin.ask('e', 5), "tik 5\r\n");
}

TEST(Sketch, DisabledInterruptsArriveLater)
{
    FakePlugin plugin;
    plugin.start();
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
    plugin.start();
    plugin.run(30);
    plugin.button = true;
    plugin.run(30);
    plugin.button = false;  // Yalnızca RISING dinlenir
    EXPECT_EQ(plugin.ask('b', 5), "buton 31\r\n");
}

TEST(Sketch, WritesPwmAndPlainPins)
{
    FakePlugin plugin;
    plugin.start();
    plugin.ask('p', 10);
    EXPECT_EQ(plugin.duties, (std::vector<float>{0.2f, 1.0f, 0.0f}));
    ASSERT_EQ(plugin.led.size(), 1u);
    EXPECT_TRUE(plugin.led[0].second);
}

TEST(Sketch, SerialIsAsSlowAsItsBaudRate)
{
    FakePlugin plugin;
    plugin.start();
    const std::string answer = plugin.ask('s', 120);
    ASSERT_GT(answer.size(), 100u);
    EXPECT_EQ(answer.substr(0, 100), std::string(100, '.'));
    EXPECT_NEAR(std::stoi(answer.substr(106)), 37, 1) << answer;
}

/// Kablolama hatasını döndürür
std::string wiring_error(FakePlugin& plugin)
{
    try {
        plugin.start();
    } catch (const std::runtime_error& error) {
        return error.what();
    }
    return "";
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
