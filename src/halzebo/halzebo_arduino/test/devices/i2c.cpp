/// test_i2c.cc'nin hatta taktığı iki komponent.

#include <algorithm>
#include <stdexcept>
#include <vector>

#include "halzebo/component.hpp"
#include "halzebo/i2c.hpp"

namespace {

class Chip : public halzebo::Component {
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        registers_.connect(halzebo::required<int>(sdf, "address"));
        for (int number = 0; number < 14; ++number) {
            registers_.set(static_cast<std::uint8_t>(number), 0);
        }
        registers_.set(0x0F, 0xB3);
        registers_.set(0x20, {0, 0});
        registers_.set(0x30, {0, 1});
        registers_.on_write([this](std::uint8_t number, std::uint8_t) {
            if (number == 0x30) {
                registers_.set(0x20, {0, 0});
            }
        });
        registers_.on_read([this](std::uint8_t number) {
            if (number == 0x31) {
                registers_.set(number, 0);
            }
        });
    }

    /// Her adımda bir azalır: koddan önce de ölçüm olmalı
    void update(gz::sim::EntityComponentManager&) override { registers_.set_be16(0x10, --value_); }

    halzebo::board::I2cRegisters registers_;
    double value_ = -32760;  // birkaç adım sonra 16 bite sığmaz
};
HALZEBO_COMPONENT(Chip)

/// Yazmacı yoktur: son yazılanı geri verir, sıfır içereni kabul etmez, '!' gelince bozulur
class Echo : public halzebo::Component {
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        i2c_.connect(halzebo::required<int>(sdf, "address"));
        i2c_.on_write([this](const std::uint8_t* data, std::size_t size) {
            if (std::count(data, data + size, '!') > 0) {
                throw std::runtime_error("yankı bozuldu");
            }
            if (std::count(data, data + size, 0) > 0) {
                return false;
            }
            bytes_.assign(data, data + size);
            return true;
        });
        i2c_.on_read([this](std::uint8_t* data, std::size_t size) {
            std::copy_n(bytes_.begin(), std::min(size, bytes_.size()), data);
        });
    }

    halzebo::board::I2c i2c_;
    std::vector<std::uint8_t> bytes_;
};
HALZEBO_COMPONENT(Echo)

}  // namespace
