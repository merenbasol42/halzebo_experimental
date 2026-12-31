/// @file Arduino.h
/// @brief Arduino'nun Gazebo kartı. Sketch bunu gerçek karttaki gibi görür; işlevlerin
///        karşılığı core.cpp'dedir, pinlere takılı komponentler model dosyasındadır.
///
/// Karşılığı olmayan bir işlev (ledcAttach, Serial1...) derlenirken ya da bağlanırken hata
/// verir. Derlenip de işini yapamayan (INPUT_PULLUP, LOW kesmesi...) terminale uyarı yazar.

#pragma once

#ifndef HOST
#define HOST  // API'nin atexit bildirimi Linux'unkiyle çakışır; bununla kapanır
#include "api/ArduinoAPI.h"
#undef HOST
#else
#include "api/ArduinoAPI.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif
void interrupts(void);
void noInterrupts(void);
/// analogRead'in bit sayısı, 1..31. Çağrılmazsa 10'dur (0..1023); ESP32'de 12'dir (0..4095).
/// Uno'da bu işlev yoktur.
void analogReadResolution(int bits);
#ifdef __cplusplus
}
#endif

#define digitalPinToInterrupt(pin) (pin)
#define NOT_AN_INTERRUPT (-1)
#define LED_BUILTIN 13

// Analog girişler Uno'daki numaralardadır: model dosyasında A0'ın karşılığı <pin>14</pin>.
// Numaralar kartlar arasında değişir, sketch'te A0 yazın.
__attribute__((unused)) static const uint8_t A0 = 14, A1 = 15, A2 = 16, A3 = 17, A4 = 18, A5 = 19,
                                             A6 = 20, A7 = 21;

// ESP32 ve ESP8266 kesme işlevlerini RAM'e koydurur; burada anlamı yoktur
#define IRAM_ATTR
#define ICACHE_RAM_ATTR

#ifdef __cplusplus
#include "api/HardwareSerial.h"

using namespace arduino;

namespace halzebo {

/// Kartın tek seri portu: model dosyasındaki <serial> yolunda açılır. Gönderme, begin()'de
/// verilen hızda sürer; 64 baytlık tampon dolunca gerçek karttaki gibi yazan bekler.
class SerialPort final : public HardwareSerial {
public:
    void begin(unsigned long baud) override;
    void begin(unsigned long baud, uint16_t) override { begin(baud); }
    void end() override { begin(0); }
    int available() override;
    int availableForWrite() override;
    int peek() override;
    int read() override;
    void flush() override;
    size_t write(uint8_t byte) override { return write(&byte, 1); }
    size_t write(const uint8_t* data, size_t size) override;
    // Bunlar olmadan write(0), sıfır mı boş gösterici mi belli olmadığı için derlenmez
    size_t write(int value) { return write(static_cast<uint8_t>(value)); }
    size_t write(unsigned value) { return write(static_cast<uint8_t>(value)); }
    size_t write(long value) { return write(static_cast<uint8_t>(value)); }
    size_t write(unsigned long value) { return write(static_cast<uint8_t>(value)); }
    using Print::write;
    operator bool() override { return baud_ != 0; }

private:
    unsigned long unsent() const;

    unsigned long baud_ = 0;
    uint64_t sent_at_ns_ = 0;  ///< Yazılanların tamamının hattan çıkacağı an
    uint8_t received_[64];
    size_t received_count_ = 0;
};

}  // namespace halzebo

extern halzebo::SerialPort Serial;
#endif
