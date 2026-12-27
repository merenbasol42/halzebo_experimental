/// @file wire.cpp
/// @brief I2C hattı: sketch'in baytlarını adresteki simüle aygıta iletir, hattın süresini sayar.

#include "Wire.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

#include "halzebo/i2c_bus.hpp"

TwoWire Wire;

namespace {

// Aygıtlar genel nesnelerdir ve kurulma sıraları belli değildir; bunlar onlardan önce hazırdır
halzebo::I2cPort* devices[128];
int wrong_address = -1;
int shared_address = -1;
bool missing_reported = false;

std::string hex(int address)
{
    char text[16];
    std::snprintf(text, sizeof(text), "0x%02X", static_cast<unsigned>(address));
    return text;
}

/// Kitaplıkların çoğu yalnızca "bulunamadı" der; nedeni bir kez yazılır, adres tarayanlar için
/// yinelenmez.
halzebo::I2cPort* device_at(std::uint8_t address)
{
    halzebo::I2cPort* device = address < 128 ? devices[address] : nullptr;
    if (!device && !missing_reported) {
        missing_reported = true;
        std::string connected;
        for (const halzebo::I2cPort* other : devices) {
            if (other) {
                connected += (connected.empty() ? "" : ", ") + hex(other->address);
            }
        }
        std::fprintf(stderr, "[halzebo] I2C: %s adresinde aygıt yok (takılı olanlar: %s).\n",
                     hex(address).c_str(), connected.empty() ? "yok" : connected.c_str());
    }
    return device;
}

}  // namespace

namespace halzebo {

void connect_i2c(int address, I2cPort& device)
{
    if (address < 0x08 || address > 0x77) {
        wrong_address = address;
    } else if (devices[address]) {
        shared_address = address;
    } else {
        device.address = static_cast<std::uint8_t>(address);
        devices[address] = &device;
    }
}

void check_i2c()
{
    if (wrong_address != -1) {
        throw std::runtime_error("I2C adresi " + hex(wrong_address) +
                                 " olamaz; 7 bitliktir, 0x08 ile 0x77 arasındadır");
    }
    if (shared_address != -1) {
        throw std::runtime_error("I2C adresi " + hex(shared_address) + " iki aygıta verilmiş");
    }
}

void update_i2c(void* ecm, std::uint64_t model)
{
    for (I2cPort* device : devices) {
        if (device) {
            device->update_from(ecm, model);
        }
    }
}

/// Adresle birlikte her bayt 9 bittir (sonuncusu onay); başlangıç ve bitiş birer bit sayılır.
void TwoWire::spend_bytes(size_t count) const
{
    const std::uint64_t bits = 9 * (count + 1) + 2;
    delayMicroseconds(static_cast<unsigned>((bits * 1000000 + clock_ - 1) / clock_));
}

void TwoWire::beginTransmission(uint8_t address)
{
    address_ = address;
    to_send_count_ = 0;
    overflow_ = false;
}

size_t TwoWire::write(uint8_t byte) { return write(&byte, 1); }

size_t TwoWire::write(const uint8_t* data, size_t size)
{
    const size_t space = BUFFER_LENGTH - to_send_count_;
    if (size > space) {
        overflow_ = true;
        size = space;
    }
    std::memcpy(to_send_ + to_send_count_, data, size);
    to_send_count_ += size;
    return size;
}

uint8_t TwoWire::endTransmission(bool)
{
    const size_t count = to_send_count_;
    to_send_count_ = 0;
    if (!begun_) {
        return 4;
    }
    if (overflow_) {
        return 1;
    }
    I2cPort* device = device_at(address_);
    if (!device) {
        spend_bytes(0);
        return 2;
    }
    const bool accepted = device->write(to_send_, count);
    spend_bytes(count);
    return accepted ? 0 : 3;
}

size_t TwoWire::requestFrom(uint8_t address, size_t size, bool)
{
    received_count_ = received_next_ = 0;
    I2cPort* device = begun_ ? device_at(address) : nullptr;
    if (!device) {
        spend_bytes(0);
        return 0;
    }
    size = size < BUFFER_LENGTH ? size : BUFFER_LENGTH;
    device->read(received_, size);
    received_count_ = size;
    spend_bytes(size);
    return size;
}

}  // namespace halzebo
