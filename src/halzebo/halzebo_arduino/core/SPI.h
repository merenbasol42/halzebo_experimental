/// @file SPI.h
/// @brief SPI hattı. Kod ve kitaplıklar bunu gerçek karttaki gibi görür. Hatta takılı komponentleri
///        proje kendisi yazar: halzebo/spi.hpp.
///
/// beginTransaction()'da verilen hızda sürer: 1 MHz'de bir bayt 8 us'dir. Hiç verilmemişse 4 MHz,
/// mod 0'dır. Seçili komponent yoksa boş hattaki gibi 0xFF okunur ve bir kez uyarı yazılır.

#pragma once

#include <Arduino.h>

#include "api/HardwareSPI.h"

namespace halzebo {

class SpiBus final : public HardwareSPI {
public:
    void begin() override { begun_ = true; }
    /// ESP32'deki biçim. Simülasyonda hat tektir, pinler denetlenmez.
    void begin(int /*sck*/, int /*miso*/, int /*mosi*/, int /*ss*/ = -1) { begin(); }
    void end() override { begun_ = false; }

    uint8_t transfer(uint8_t byte) override;
    uint16_t transfer16(uint16_t data) override;
    void transfer(void* data, size_t size) override;

    void beginTransaction(SPISettings settings) override { settings_ = settings; }
    void endTransaction() override {}

    // Kod kesmelerle bölünmez, hattı onlardan korumak gerekmez
    void usingInterrupt(int) override {}
    void notUsingInterrupt(int) override {}
    void attachInterrupt() override {}
    void detachInterrupt() override {}

private:
    uint8_t exchange(uint8_t byte) const;

    bool begun_ = false;
    SPISettings settings_;
};

}  // namespace halzebo

extern halzebo::SpiBus SPI;
