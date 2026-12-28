/// @file i2c.hpp
/// @brief Komponentin I2C ucu. board::Pin gibi komponentin içine konur, configure() içinde takılır.
///
/// Çiplerin çoğu bir yazmaç tablosudur. Hep 25 derece gösteren bir sıcaklık sensörü:
///
///     class Thermometer : public halzebo::Component {
///         void configure(const sdf::Element& sdf, const gz::sim::Model&,
///                        gz::sim::EntityComponentManager&) override
///         {
///             registers_.connect(halzebo::required<int>(sdf, "address"));
///             registers_.set_be16(0x00, 25.0 * 256);
///         }
///         halzebo::board::I2cRegisters registers_;
///     };
///     HALZEBO_COMPONENT(Thermometer)
///
///     <component type="Thermometer"> <address>0x48</address> </component>
///
/// Yazmaç düzenine uymayan çipler I2c'yi kullanır, ham baytları kendisi işler.

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>

#include "halzebo/registers.hpp"

namespace halzebo::board {

class I2c {
public:
    I2c() = default;
    ~I2c();
    I2c(const I2c&) = delete;
    I2c& operator=(const I2c&) = delete;

    /// Hatta bu adresle takar. Gerçek hattaki gibi, bir adreste tek komponent olabilir.
    void connect(int address);
    int address() const { return address_; }  ///< Takılı değilse -1

    /// Kodun yolladığı baytlar; adres yoklanırken `size` sıfırdır. Kabul edilmezse false döndürün.
    void on_write(std::function<bool(const std::uint8_t* data, std::size_t size)> callback)
    {
        on_write_ = std::move(callback);
    }

    /// Kodun istediği baytlar. Doldurulmayanlar, boş hattaki gibi 0xFF kalır.
    void on_read(std::function<void(std::uint8_t* data, std::size_t size)> callback)
    {
        on_read_ = std::move(callback);
    }

    // Wire'ın çağırdıkları
    bool write(const std::uint8_t* data, std::size_t size);
    void read(std::uint8_t* data, std::size_t size);

private:
    int address_ = -1;
    std::function<bool(const std::uint8_t*, std::size_t)> on_write_;
    std::function<void(std::uint8_t*, std::size_t)> on_read_;
};

/// I2C'den okunup yazılan yazmaçlar. Kodun yazdığı ilk bayt yazmacı seçer; sonraki yazma ve
/// okumalar oradan sırayla ilerler.
class I2cRegisters : public Registers {
public:
    I2cRegisters();
    void connect(int address);

private:
    std::uint8_t next_ = 0;
    I2c i2c_;
};

}  // namespace halzebo::board
