/// @file gazebo_hal.hpp
/// @brief HAL'in ve kartın Gazebo karşılığı, uygulamayı eklentiye tanıtan HALZEBO_APP.

#pragma once

#include <stdexcept>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>

#include "halzebo/hal.hpp"
#include "halzebo/host.h"

namespace halzebo {

/// Çağrıları, eklentinin verdiği işlev tablosuna iletir.
class GazeboHal : public Hal<GazeboHal> {
public:
    explicit GazeboHal(const halzebo_host_t& host) : host_(host) {}

    void pwm_write_impl(std::uint8_t channel, float duty)
    {
        host_.pwm_write(host_.context, channel, duty);
    }
    void gpio_write_impl(std::uint8_t pin, bool level)
    {
        host_.gpio_write(host_.context, pin, level);
    }
    bool gpio_read_impl(std::uint8_t pin) { return host_.gpio_read(host_.context, pin); }
    std::int32_t encoder_ticks_impl(std::uint8_t encoder)
    {
        return host_.encoder_ticks(host_.context, encoder);
    }
    std::uint32_t time_us_impl() { return host_.time_us(host_.context); }
    std::size_t serial_read_impl(std::uint8_t* data, std::size_t size)
    {
        return host_.serial_read(host_.context, data, size);
    }
    std::size_t serial_write_impl(const std::uint8_t* data, std::size_t size)
    {
        return host_.serial_write(host_.context, data, size);
    }

private:
    halzebo_host_t host_;
};

/// Yalnızca ortak donanımı olan kart. Kendi sensörünüzü eklemek için bundan türetin:
///
///     struct MyBoard : halzebo::GazeboBoard {
///         using GazeboBoard::GazeboBoard;
///         halzebo::GazeboImu imu{"imu_link"};
///
///         void update(gz::sim::EntityComponentManager& ecm, const gz::sim::Model& model)
///         {
///             imu.update(ecm, model);
///         }
///     };
struct GazeboBoard {
    explicit GazeboBoard(const halzebo_host_t& host) : hal(host) {}

    /// Açılışta ve her step()'ten hemen önce, fizik ile aynı iş parçacığında çağrılır.
    /// Açılışta atılan std::exception eklentinin hata iletisi olur ve uygulama başlamaz.
    void update(gz::sim::EntityComponentManager&, const gz::sim::Model&) {}

    GazeboHal hal;
};

}  // namespace halzebo

/// `Application<Board>` sınıfını eklentinin yükleyeceği uygulama yapar. Uygulamanın şablon
/// adı verilir: HALZEBO_APP(my_robot::App, halzebo::GazeboBoard). Tek bir .cpp'de bulunmalıdır.
#define HALZEBO_APP(Application, Board)                                                 \
    extern "C" __attribute__((visibility("default"))) halzebo_app_t HALZEBO_BIND(        \
        const halzebo_host_t* host)                                                     \
    {                                                                                   \
        static Board board{*host};                                                      \
        static Application<Board> app{board};                                           \
        return {[] { app.init(); }, [] { app.step(); },                                 \
                [](void* ecm, std::uint64_t model) {                                    \
                    board.update(*static_cast<gz::sim::EntityComponentManager*>(ecm),   \
                                 gz::sim::Model(model));                                \
                },                                                                      \
                [](const char*, const void*, std::uint64_t, void*) {                    \
                    throw std::runtime_error("<component> yalnızca Arduino koduyla "    \
                                             "kullanılabilir");                         \
                },                                                                      \
                [] {}, [](void*) {}};                                                   \
    }
