/// @file i2c_device.hpp
/// @brief Simüle I2C aygıtı yazmak için. Halzebo hattı sağlar, hatta takılacak çipi proje yazar.
///
/// Çiplerin çoğu bir yazmaç tablosudur: I2cRegisters'tan türetip yazmaçları doldurun.
///
///     class Thermometer : public halzebo::I2cRegisters {
///     public:
///         Thermometer() { set(0x0F, 0xB3); }   // kimlik yazmacı
///
///         void update(gz::sim::EntityComponentManager&, const gz::sim::Model&) override
///         {
///             set_be16(0x00, 25.0 * 128);
///         }
///     };
///     static halzebo::I2cConnection<Thermometer> thermometer{0x48};
///
/// Dosya halzebo_add_sketch'e DEVICES ile verilir. Sketch onu görmez, gerçek karta gitmez.
/// Yazmaç düzenine uymayan çipler I2cDevice'tan türer, ham baytları kendisi işler.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <utility>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>

#include "halzebo/i2c_bus.hpp"

namespace halzebo {

/// write() ve read(), sketch çalışırken çağrılır; istisna atmamalıdır.
class I2cDevice : public I2cPort {
public:
    /// Açılışta ve sketch her sürdürülmeden önce çağrılır: ölçümü Gazebo'dan alın. Açılışta
    /// atılan std::exception eklentinin hata iletisi olur ve uygulama başlamaz.
    virtual void update(gz::sim::EntityComponentManager&, const gz::sim::Model&) {}

private:
    void update_from(void* ecm, std::uint64_t model) final
    {
        update(*static_cast<gz::sim::EntityComponentManager*>(ecm), gz::sim::Model(model));
    }
};

/// 8 bit adresli yazmaçları olan çip. Sketch'in yazdığı ilk bayt yazmacı seçer; sonraki yazma ve
/// okumalar oradan sırayla ilerler.
///
/// set() ile hiç değer verilmemiş yazmaç çipte yok sayılır: sketch ona dokunursa bir kez uyarı
/// yazılır. Böylece unutulan bir özellik çalışıyormuş gibi görünmez.
class I2cRegisters : public I2cDevice {
protected:
    void set(std::uint8_t number, std::uint8_t value)
    {
        values_[number] = value;
        exists_[number] = true;
    }

    /// 16 bitlik işaretli değeri iki yazmaca yazar: yüksek bayt önce (be) ya da sonra (le).
    /// Sığmayan ölçüm, gerçek çipteki gibi en büyük değerde kalır.
    void set_be16(std::uint8_t number, double value)
    {
        const std::uint16_t bits = to_int16(value);
        set(number, static_cast<std::uint8_t>(bits >> 8));
        set(static_cast<std::uint8_t>(number + 1), static_cast<std::uint8_t>(bits));
    }
    void set_le16(std::uint8_t number, double value)
    {
        const std::uint16_t bits = to_int16(value);
        set(number, static_cast<std::uint8_t>(bits));
        set(static_cast<std::uint8_t>(number + 1), static_cast<std::uint8_t>(bits >> 8));
    }

    /// Art arda gelen yazmaçlar: set(0x19, {0, 0, 0}), set_be16(0x3B, {x, y, z})
    void set(std::uint8_t number, std::initializer_list<std::uint8_t> values)
    {
        for (const std::uint8_t value : values) {
            set(number++, value);
        }
    }
    void set_be16(std::uint8_t number, std::initializer_list<double> values)
    {
        for (const double value : values) {
            set_be16(number, value);
            number = static_cast<std::uint8_t>(number + 2);
        }
    }
    void set_le16(std::uint8_t number, std::initializer_list<double> values)
    {
        for (const double value : values) {
            set_le16(number, value);
            number = static_cast<std::uint8_t>(number + 2);
        }
    }

    std::uint8_t get(std::uint8_t number) const { return values_[number]; }

    /// Sketch bir yazmaca yazınca ya da okuyunca bir şey olması gerekiyorsa bunları ezin:
    /// sıfırlama biti, okununca silinen bayrak gibi.
    virtual void on_write(std::uint8_t number, std::uint8_t value) { set(number, value); }
    virtual std::uint8_t on_read(std::uint8_t number) { return get(number); }

private:
    static std::uint16_t to_int16(double value)
    {
        return static_cast<std::uint16_t>(
            static_cast<std::int16_t>(std::lround(std::clamp(value, -32768.0, 32767.0))));
    }

    bool exists(std::uint8_t number, const char* action)
    {
        if (!exists_[number] && !reported_[number]) {
            reported_[number] = true;
            std::fprintf(stderr, "[halzebo] I2C 0x%02X: sketch 0x%02X yazmacını %s, ama simüle "
                         "aygıtta bu yazmaç yok.\n", address, number, action);
        }
        return exists_[number];
    }

    bool write(const std::uint8_t* data, std::size_t size) final
    {
        if (size > 0) {
            next_ = data[0];
        }
        for (std::size_t i = 1; i < size; ++i, ++next_) {
            if (exists(next_, "yazdı")) {
                on_write(next_, data[i]);
            }
        }
        return true;
    }

    void read(std::uint8_t* data, std::size_t size) final
    {
        for (std::size_t i = 0; i < size; ++i, ++next_) {
            data[i] = exists(next_, "okudu") ? on_read(next_) : 0;
        }
    }

    std::uint8_t values_[256] = {};
    bool exists_[256] = {};
    bool reported_[256] = {};
    std::uint8_t next_ = 0;
};

/// Aygıtı adresine takar; adresten sonrakiler aygıtın kurucusuna verilir. Gerçek hatta olduğu
/// gibi, aynı adrese iki aygıt takılamaz.
template <class Device>
class I2cConnection {
public:
    template <class... Arguments>
    explicit I2cConnection(int address, Arguments&&... arguments)
        : device_(std::forward<Arguments>(arguments)...)
    {
        connect_i2c(address, device_);
    }

private:
    Device device_;
};

}  // namespace halzebo
