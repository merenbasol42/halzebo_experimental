/// @file Wire.h
/// @brief I2C hattı. Sketch ve kitaplıklar bunu gerçek karttaki gibi görür. Hatta takılı
///        komponentleri proje kendisi yazar: halzebo/i2c.hpp.
///
/// Uno'nunki gibi bir seferde en çok 32 bayt taşır ve setClock() hızında sürer: 100 kHz'de 14 bayt
/// okumak 1,5 ms'dir. Kart yalnızca denetleyicidir; Wire.begin(adres) derlenmez.

#pragma once

#include <Arduino.h>

#define BUFFER_LENGTH 32
#define WIRE_HAS_END 1

namespace halzebo {

class TwoWire final : public Stream {
public:
    void begin() { begun_ = true; }
    /// ESP32 ve STM32'deki biçim. Simülasyonda hat tektir, pinler denetlenmez.
    void begin(int /*sda*/, int /*scl*/, uint32_t frequency = 0)
    {
        begin();
        setClock(frequency);
    }
    void end() { begun_ = false; }
    void setClock(uint32_t frequency)
    {
        if (frequency > 0) {
            clock_ = frequency;
        }
    }

    /// Kartı hatta çip yapan işlevler: kart yalnızca denetleyici olduğu için `callback` hiç
    /// çağrılmaz, bir uyarı yazılır. SerialTransfer gibi, kullanmasanız da onları derleyen
    /// kitaplıklar için vardır.
    void onReceive(void (*callback)(int));
    void onRequest(void (*callback)());

    void beginTransmission(uint8_t address);
    /// 0: tamam, 1: 32 bayttan uzun, 2: adreste komponent yok, 3: komponent veriyi geri çevirdi,
    /// 4: Wire.begin() çağrılmamış
    uint8_t endTransmission(bool stop = true);
    /// Okunan bayt sayısını döndürür; adreste komponent yoksa 0
    size_t requestFrom(uint8_t address, size_t size, bool stop = true);

    size_t write(uint8_t byte) override;
    size_t write(const uint8_t* data, size_t size) override;
    // Bunlar olmadan write(0), sıfır mı boş gösterici mi belli olmadığı için derlenmez
    size_t write(int value) { return write(static_cast<uint8_t>(value)); }
    size_t write(unsigned value) { return write(static_cast<uint8_t>(value)); }
    size_t write(long value) { return write(static_cast<uint8_t>(value)); }
    size_t write(unsigned long value) { return write(static_cast<uint8_t>(value)); }
    using Print::write;

    int available() override { return static_cast<int>(received_count_ - received_next_); }
    int peek() override { return available() > 0 ? received_[received_next_] : -1; }
    int read() override { return available() > 0 ? received_[received_next_++] : -1; }

private:
    void spend_bytes(size_t count) const;

    bool begun_ = false;
    uint32_t clock_ = 100000;
    uint8_t address_ = 0;
    uint8_t to_send_[BUFFER_LENGTH];
    size_t to_send_count_ = 0;
    bool overflow_ = false;
    uint8_t received_[BUFFER_LENGTH];
    size_t received_count_ = 0;
    size_t received_next_ = 0;
};

}  // namespace halzebo

using halzebo::TwoWire;
extern TwoWire Wire;
