/// @file esp_hal.hpp
/// @brief HAL'in ESP32-S3 karşılığı: PWM'i LEDC, enkoderi PCNT donanımı yapar; seri port
///        kartın dahili USB'sidir (bilgisayarda /dev/ttyACM*).

#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/pulse_cnt.h"
#include "halzebo/hal.hpp"

namespace tamr {

class EspHal : public halzebo::Hal<EspHal> {
public:
    /// Donanımı kurar, motorlar durur. Uygulamanın init()'inden önce bir kez çağrılır.
    void begin();

    void pwm_write_impl(std::uint8_t channel, float duty);
    void gpio_write_impl(std::uint8_t pin, bool level);
    bool gpio_read_impl(std::uint8_t pin);
    /// En az 100 ms'de bir çağrılmalıdır: donanım sayacı 16 bittir, farklar burada toplanır.
    std::int32_t encoder_ticks_impl(std::uint8_t encoder);
    std::uint32_t time_us_impl();
    std::size_t serial_read_impl(std::uint8_t* data, std::size_t size);
    /// Ya hepsini yazar ya hiçbirini: dolu tampon iletiyi ortadan bölmez.
    std::size_t serial_write_impl(const std::uint8_t* data, std::size_t size);

private:
    struct Encoder {
        pcnt_unit_handle_t unit = nullptr;
        int last_count = 0;
        std::uint32_t ticks = 0;
    };

    Encoder encoders_[2];
};

}  // namespace tamr
