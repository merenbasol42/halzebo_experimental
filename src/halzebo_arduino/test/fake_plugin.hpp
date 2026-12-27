/// @file fake_plugin.hpp
/// @brief Sketch'i Gazebo'suz çalıştırır: eklentinin yerinde, adımları elle ilerleten bir sahtesi var.

#pragma once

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
#include <gz/sim/EntityComponentManager.hh>
#include <sdf/Plugin.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>

#include "halzebo/host.h"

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
    void start(const char* sketch)
    {
        ASSERT_FALSE(dlopen(sketch, RTLD_LAZY | RTLD_NOLOAD)) << "önceki sketch bellekte kalmış";
        library_ = dlopen(sketch, RTLD_NOW | RTLD_LOCAL);
        ASSERT_TRUE(library_) << dlerror();
        const auto bind = reinterpret_cast<halzebo_bind_t>(dlsym(library_, HALZEBO_BIND_SYMBOL));
        ASSERT_TRUE(bind);
        const halzebo_host_t host = table();
        app_ = bind(&host);
        sdf::Root root;
        const auto errors = root.LoadSdfString(
            "<sdf version='1.10'><world name='w'><plugin filename='f' name='n'>" + components +
            "</plugin></world></sdf>");
        ASSERT_TRUE(errors.empty()) << errors.front().Message();
        const sdf::ElementConstPtr plugin = root.WorldByIndex(0)->Plugins().at(0).Element();
        for (auto part = plugin->FindElement("component"); part;
             part = part->GetNextElement("component")) {
            app_.add_component(part->Get<std::string>("type").c_str(), part.get(), 0, &ecm_);
        }
        app_.check_wiring();
        app_.update(&ecm_, 0);
        app_.update_components(&ecm_);
        app_.init();
        app_.step();
    }

    void run(int milliseconds, const std::function<void()>& each = [] {})
    {
        for (int i = 0; i < milliseconds; ++i) {
            time_us += kPeriodUs;
            each();
            app_.update_components(&ecm_);
            app_.update(&ecm_, 0);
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

    /// Sketch'in .so'sunda dışa açılmış bir nesne
    template <typename T>
    T& exported(const char* name)
    {
        void* symbol = dlsym(library_, name);
        if (!symbol) {
            throw std::runtime_error(std::string(name) + " dışa açılmamış");
        }
        return *static_cast<T*>(symbol);
    }

    std::string components;  ///< Model dosyasındaki <component> elemanları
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
    gz::sim::EntityComponentManager ecm_;  ///< Boş: komponentler ölçümlerini kendileri uydurur
};
