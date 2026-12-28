/// @file fake_plugin.hpp
/// @brief Sketch'i Gazebo'suz çalıştırır: eklentinin yerinde, adımları elle ilerleten bir sahtesi var.

#pragma once

#include <dlfcn.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>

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

    /// Eklenti gibi: yükler, komponentleri takar, ilk adımda init ve step çağırır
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
        app_.finish_components();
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
    std::uint32_t time_us = 0;
    std::string to_sketch;
    std::string written;

private:
    halzebo_host_t table()
    {
        halzebo_host_t host{};
        host.context = this;
        host.period_us = kPeriodUs;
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
        return host;
    }

    void* library_ = nullptr;
    halzebo_app_t app_{};
    gz::sim::EntityComponentManager ecm_;  ///< Boş: komponentler ölçümlerini kendileri uydurur
};
