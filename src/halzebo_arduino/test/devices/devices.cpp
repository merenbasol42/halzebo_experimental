/// test_i2c.cc'nin hatta taktığı iki aygıt.

#include <algorithm>
#include <vector>

#include "halzebo/i2c_device.hpp"

namespace {

class Chip : public halzebo::I2cRegisters {
public:
    explicit Chip(std::uint8_t identity)
    {
        for (int number = 0; number < 14; ++number) {
            set(static_cast<std::uint8_t>(number), 0);
        }
        set(0x0F, identity);
        set(0x20, 0);
        set(0x21, 0);
        set(0x30, 0);
        set(0x31, 1);
    }

    /// Her güncellemede bir azalır: ilk step()'ten önce de ölçüm olmalı
    void update(gz::sim::EntityComponentManager&, const gz::sim::Model&) override
    {
        set_be16(0x10, --value_);
    }

private:
    void on_write(std::uint8_t number, std::uint8_t value) override
    {
        if (number == 0x30) {
            set(0x20, 0);
            set(0x21, 0);
        } else {
            set(number, value);
        }
    }

    std::uint8_t on_read(std::uint8_t number) override
    {
        const std::uint8_t value = get(number);
        if (number == 0x31) {
            set(number, 0);
        }
        return value;
    }

    double value_ = -32760;  // birkaç adım sonra 16 bite sığmaz
};

/// Yazmacı yoktur: son yazılanı geri verir, sıfır içereni kabul etmez
class Echo : public halzebo::I2cDevice {
public:
    bool write(const std::uint8_t* data, std::size_t size) override
    {
        if (std::count(data, data + size, 0) > 0) {
            return false;
        }
        bytes_.assign(data, data + size);
        return true;
    }

    void read(std::uint8_t* data, std::size_t size) override
    {
        for (std::size_t i = 0; i < size; ++i) {
            data[i] = i < bytes_.size() ? bytes_[i] : 0xFF;
        }
    }

private:
    std::vector<std::uint8_t> bytes_;
};

halzebo::I2cConnection<Chip> chip{0x48, 0xB3};
halzebo::I2cConnection<Echo> echo{0x50};

}  // namespace
