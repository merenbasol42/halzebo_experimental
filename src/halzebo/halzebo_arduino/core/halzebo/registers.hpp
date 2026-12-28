/// @file registers.hpp
/// @brief Çiplerin yazmaç tablosu. Komponent bunu I2cRegisters (i2c.hpp) ya da SpiRegisters
///        (spi.hpp) olarak kullanır: yazmaçlar aynıdır, yalnızca hat değişir.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <initializer_list>
#include <string>
#include <utility>

namespace halzebo::board {

/// 8 bit numaralı, 8 bitlik yazmaçlar.
///
/// set() ile hiç değer verilmemiş yazmaç çipte yok sayılır: kod ona dokunursa bir kez uyarı
/// yazılır. Böylece unutulan bir özellik çalışıyormuş gibi görünmez.
class Registers {
public:
    Registers(const Registers&) = delete;
    Registers& operator=(const Registers&) = delete;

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

    /// Kod bir yazmaca yazdıktan ya da onu okuduktan hemen sonra çağrılır: sıfırlama biti, okununca
    /// silinen bayrak gibi. İçinde set() ve get() kullanılabilir, Gazebo'ya erişilemez.
    void on_write(std::function<void(std::uint8_t number, std::uint8_t value)> callback)
    {
        on_write_ = std::move(callback);
    }
    void on_read(std::function<void(std::uint8_t number)> callback)
    {
        on_read_ = std::move(callback);
    }

protected:
    using Values = std::array<std::uint8_t, 256>;

    Registers() = default;
    ~Registers() = default;

    const Values& values() const { return values_; }

    /// Kodun yazması
    void store(std::uint8_t number, std::uint8_t value)
    {
        if (!exists(number, "yazdı")) {
            return;
        }
        values_[number] = value;
        if (on_write_) {
            on_write_(number, value);
        }
    }

    /// Kodun okuması; değer `from`'dan alınır
    std::uint8_t fetch(std::uint8_t number, const Values& from)
    {
        if (!exists(number, "okudu")) {
            return 0;
        }
        const std::uint8_t value = from[number];
        if (on_read_) {
            on_read_(number);
        }
        return value;
    }

    std::string name_;  ///< Uyarılarda yazılır: "I2C 0x68"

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
            std::fprintf(stderr, "[halzebo] %s: kod 0x%02X yazmacını %s, ama komponentte bu "
                         "yazmaç yok.\n", name_.c_str(), number, action);
        }
        return exists_[number];
    }

    Values values_{};
    std::array<bool, 256> exists_{};
    std::array<bool, 256> reported_{};
    std::function<void(std::uint8_t, std::uint8_t)> on_write_;
    std::function<void(std::uint8_t)> on_read_;
};

}  // namespace halzebo::board
