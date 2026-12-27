/// @file spi.cpp
/// @brief SPI hattı: kodun baytlarını seçili komponente iletir, hattın süresini sayar.

#include "SPI.h"

#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "halzebo/component_port.hpp"
#include "halzebo/spi.hpp"

halzebo::SpiBus SPI;

namespace {

halzebo::board::Spi* devices[256];  // CS pinine göre

/// Kitaplıkların çoğu yalnızca "bulunamadı" der; her nedenin açıklaması bir kez yazılır
void report(bool& reported, const std::string& message)
{
    if (!reported) {
        reported = true;
        std::fprintf(stderr, "[halzebo] SPI: %s\n", message.c_str());
    }
}

std::string connected_devices()
{
    std::string pins;
    for (const auto* device : devices) {
        if (device) {
            pins += (pins.empty() ? "CS pini " : ", ") + std::to_string(device->cs());
        }
    }
    return pins.empty() ? "yok" : pins;
}

std::uint8_t reversed(std::uint8_t byte)
{
    std::uint8_t result = 0;
    for (int bit = 0; bit < 8; ++bit) {
        result = static_cast<std::uint8_t>(result << 1 | (byte >> bit & 1));
    }
    return result;
}

}  // namespace

namespace halzebo {

namespace board {

void Spi::connect(int cs, std::initializer_list<int> modes)
{
    for (const int mode : modes) {
        if (mode < 0 || mode > 3) {
            throw std::runtime_error("SPI modu " + std::to_string(mode) + " olamaz; 0 ile 3 arasındadır");
        }
        modes_ |= 1u << mode;
    }
    cs_.connect(cs);
    if (devices[cs]) {
        throw std::runtime_error("CS pini " + std::to_string(cs) + " iki SPI komponentine verilmiş");
    }
    devices[cs] = this;
    set(static_cast<std::uint8_t>(cs), 1.0);
    cs_.on_change([this](const Change& change) {
        const auto& callback = change.level() ? on_deselect_ : on_select_;
        if (callback) {
            callback();
        }
    });
}

Spi::~Spi()
{
    if (cs() != -1 && devices[cs()] == this) {
        devices[cs()] = nullptr;
    }
}

std::uint8_t Spi::transfer(std::uint8_t byte)
{
    std::uint8_t answer = 0xFF;
    if (on_transfer_) {
        guarded([&] { answer = on_transfer_(byte); });
    }
    return answer;
}

SpiRegisters::SpiRegisters()
{
    spi_.on_select([this] {
        addressed_ = false;
        selected_values_ = values();
    });
    spi_.on_transfer([this](std::uint8_t byte) { return transfer(byte); });
}

void SpiRegisters::connect(int cs, std::initializer_list<int> modes)
{
    spi_.connect(cs, modes);
    name_ = "SPI, CS pini " + std::to_string(cs);
}

std::uint8_t SpiRegisters::transfer(std::uint8_t byte)
{
    if (!addressed_) {
        addressed_ = true;
        reading_ = byte & 0x80;
        next_ = byte & 0x7F;
        return 0xFF;
    }
    const std::uint8_t number = next_;
    next_ = (next_ + 1) & 0x7F;
    if (reading_) {
        return fetch(number, selected_values_);
    }
    store(number, byte);
    return 0xFF;
}

}  // namespace board

/// Süreyi saymadan bir bayt alıp verir
uint8_t SpiBus::exchange(uint8_t byte) const
{
    static bool not_begun, none_selected, many_selected, wrong_mode;
    if (!begun_) {
        report(not_begun, "SPI.begin() çağrılmadan kullanıldı; okunan her bayt 0xFF'tir.");
        return 0xFF;
    }
    // Çipler yüksek biti önce bekler; LSBFIRST ile konuşan kodun bitleri onlara ters gider
    const bool reverse = settings_.getBitOrder() == LSBFIRST;
    const std::uint8_t sent = reverse ? reversed(byte) : byte;
    std::uint8_t received = 0xFF;
    int selected = 0;
    for (auto* device : devices) {
        if (!device || !device->selected()) {
            continue;
        }
        ++selected;
        if (device->understands(settings_.getDataMode())) {
            received &= device->transfer(sent);
        } else {
            report(wrong_mode, "CS pini " + std::to_string(device->cs()) + "'deki komponent SPI_MODE" +
                                   std::to_string(settings_.getDataMode()) +
                                   " ile konuşmuyor; okunan her bayt 0xFF'tir.");
        }
    }
    if (selected == 0) {
        report(none_selected, "seçili komponent yok, okunan her bayt 0xFF'tir. Kod önce CS pinini "
                              "LOW yapmalı (takılı olanlar: " + connected_devices() + ").");
    } else if (selected > 1) {
        report(many_selected, "birden çok komponent aynı anda seçili, yanıtları karışır. Kullanılmayanın "
                              "CS pini HIGH olmalı (takılı olanlar: " + connected_devices() + ").");
    }
    return reverse ? reversed(received) : received;
}

void SpiBus::transfer(void* data, size_t size)
{
    auto* bytes = static_cast<uint8_t*>(data);
    for (size_t i = 0; i < size; ++i) {
        bytes[i] = exchange(bytes[i]);
    }
    const std::uint64_t clock = settings_.getClockFreq() > 0 ? settings_.getClockFreq() : 1;
    delayMicroseconds(static_cast<unsigned>((size * 8 * 1000000 + clock - 1) / clock));
}

uint8_t SpiBus::transfer(uint8_t byte)
{
    transfer(&byte, 1);
    return byte;
}

uint16_t SpiBus::transfer16(uint16_t data)
{
    // Hatta önce, bit sırasına göre yüksek ya da düşük bayt gider
    const bool low_first = settings_.getBitOrder() == LSBFIRST;
    const auto high = static_cast<uint8_t>(data >> 8);
    const auto low = static_cast<uint8_t>(data);
    uint8_t bytes[2] = {low_first ? low : high, low_first ? high : low};
    transfer(bytes, 2);
    return static_cast<uint16_t>(low_first ? bytes[1] << 8 | bytes[0] : bytes[0] << 8 | bytes[1]);
}

}  // namespace halzebo
