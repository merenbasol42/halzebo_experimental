/// @file wire.cpp
/// @brief I2C hattı: sketch'in baytlarını adresteki komponente iletir, hattın süresini sayar.

#include "Wire.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

#include "halzebo/component_port.hpp"
#include "halzebo/i2c.hpp"

TwoWire Wire;

namespace {

halzebo::board::I2c* devices[128];
bool missing_reported = false;

std::string hex(int address)
{
    char text[16];
    std::snprintf(text, sizeof(text), "0x%02X", static_cast<unsigned>(address));
    return text;
}

/// Kitaplıkların çoğu yalnızca "bulunamadı" der; nedeni bir kez yazılır, adres tarayanlar için
/// yinelenmez.
halzebo::board::I2c* device_at(std::uint8_t address)
{
    auto* device = address < 128 ? devices[address] : nullptr;
    if (!device && !missing_reported) {
        missing_reported = true;
        std::string connected;
        for (const auto* other : devices) {
            if (other) {
                connected += (connected.empty() ? "" : ", ") + hex(other->address());
            }
        }
        std::fprintf(stderr, "[halzebo] I2C: %s adresinde komponent yok (takılı olanlar: %s).\n",
                     hex(address).c_str(), connected.empty() ? "yok" : connected.c_str());
    }
    return device;
}

}  // namespace

namespace halzebo {

namespace board {

void I2c::connect(int address)
{
    if (address < 0x08 || address > 0x77) {
        throw std::runtime_error("I2C adresi " + hex(address) +
                                 " olamaz; 7 bitliktir, 0x08 ile 0x77 arasındadır");
    }
    if (address_ != -1) {
        throw std::runtime_error("bu I2C ucu zaten " + hex(address_) + " adresinde takılı");
    }
    if (components_finished()) {
        throw std::runtime_error("I2C " + hex(address) + ": configure() içinde takılmalı");
    }
    if (devices[address]) {
        throw std::runtime_error("I2C adresi " + hex(address) + " iki komponente verilmiş");
    }
    address_ = address;
    devices[address] = this;
}

I2c::~I2c()
{
    if (address_ != -1) {
        devices[address_] = nullptr;
    }
}

bool I2c::write(const std::uint8_t* data, std::size_t size)
{
    bool accepted = true;
    if (on_write_) {
        guarded([&] { accepted = on_write_(data, size); });
    }
    return accepted;
}

void I2c::read(std::uint8_t* data, std::size_t size)
{
    std::memset(data, 0xFF, size);
    if (on_read_) {
        guarded([&] { on_read_(data, size); });
    }
}

I2cRegisters::I2cRegisters()
{
    i2c_.on_write([this](const std::uint8_t* data, std::size_t size) {
        if (size > 0) {
            next_ = data[0];
        }
        for (std::size_t i = 1; i < size; ++i) {
            store(next_++, data[i]);
        }
        return true;
    });
    i2c_.on_read([this](std::uint8_t* data, std::size_t size) {
        for (std::size_t i = 0; i < size; ++i) {
            data[i] = fetch(next_++, values());
        }
    });
}

void I2cRegisters::connect(int address)
{
    i2c_.connect(address);
    name_ = "I2C " + hex(address);
}

}  // namespace board

/// Adresle birlikte her bayt 9 bittir (sonuncusu onay); başlangıç ve bitiş birer bit sayılır.
void TwoWire::spend_bytes(size_t count) const
{
    const std::uint64_t bits = 9 * (count + 1) + 2;
    delayMicroseconds(static_cast<unsigned>((bits * 1000000 + clock_ - 1) / clock_));
}

static void report_peripheral(const char* function)
{
    std::fprintf(stderr, "[halzebo] I2C: kod Wire.%s çağırdı, ama kart hatta çip olamaz; verdiği "
                 "işlev hiç çağrılmayacak.\n", function);
}

void TwoWire::onReceive(void (*)(int)) { report_peripheral("onReceive"); }
void TwoWire::onRequest(void (*)()) { report_peripheral("onRequest"); }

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
    board::I2c* device = device_at(address_);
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
    board::I2c* device = begun_ ? device_at(address) : nullptr;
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
