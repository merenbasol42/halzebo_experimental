/// @file esp32_hal.hpp
/// @brief HAL'in ESP32-S3 karşılığı ve uygulamayı çalıştıran görev. Siz yalnız pinleri yazarsınız:
///
///     struct Board {
///         halzebo::Esp32Hal hal{{
///             .pwm = {4, 5},
///             .gpio = {halzebo::output(6), halzebo::output(7), halzebo::input_pullup(8)},
///             .encoders = {{15, 16}, {17, 18}},
///         }};
///     };
///     static Board board;
///     static App app{board};
///
///     extern "C" void app_main()
///     {
///         board.hal.begin();
///         halzebo::run_app(app, 10);
///     }
///
/// Uygulamanın kullandığı numara, pinin listedeki sırasıdır: burada gpio_write(1, ...) GPIO 7'yi
/// sürer. Aynı numaralar simülasyonda halzebo.yaml'dadır.
///
/// PWM'i LEDC, enkoderi PCNT donanımı yapar; seri port kartın dahili USB'sidir (bilgisayarda
/// /dev/ttyACM*).
///
/// ESP32-S3 N16R8'de kullanılamayan GPIO'lar: 26-37 (flash ve PSRAM), 19-20 (USB), 43-44 (UART0);
/// 0, 3, 45 ve 46 açılış kipini seçer.

#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_err.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "halzebo/hal.hpp"

namespace halzebo {

/// Kartın bir GPIO'su. Düz sayı yazılabilir; boş bırakılan bağlı değildir.
struct Esp32Pin {
    gpio_num_t number = GPIO_NUM_NC;

    constexpr Esp32Pin() = default;
    constexpr Esp32Pin(int gpio) : number(static_cast<gpio_num_t>(gpio)) {}
    constexpr operator gpio_num_t() const { return number; }
};

struct Esp32Gpio {
    Esp32Pin pin;
    gpio_mode_t mode = GPIO_MODE_DISABLE;
    gpio_pull_mode_t pull = GPIO_FLOATING;
};

/// Çıkış: motor sürücüsünün yönü, LED, röle... Açılışta düşüktür.
constexpr Esp32Gpio output(int gpio) { return {gpio, GPIO_MODE_INPUT_OUTPUT, GPIO_FLOATING}; }
/// Giriş: seviyesini hep dışarısı belirler.
constexpr Esp32Gpio input(int gpio) { return {gpio, GPIO_MODE_INPUT, GPIO_FLOATING}; }
/// Giriş, boştayken yüksek: GPIO ile toprak arasındaki buton.
constexpr Esp32Gpio input_pullup(int gpio) { return {gpio, GPIO_MODE_INPUT, GPIO_PULLUP_ONLY}; }
/// Giriş, boştayken düşük: GPIO ile 3.3 V arasındaki buton.
constexpr Esp32Gpio input_pulldown(int gpio)
{
    return {gpio, GPIO_MODE_INPUT, GPIO_PULLDOWN_ONLY};
}

/// Sayaç artarken A, B'den önce yükselir; ters sayıyorsa ikisinin yerini değiştirin.
struct Esp32Encoder {
    Esp32Pin a;
    Esp32Pin b;
};

/// Kablolama. Boyutlar donanımın sınırıdır; fazlası derlenmez.
struct Esp32Pins {
    Esp32Pin pwm[8] = {};  ///< 20 kHz
    Esp32Gpio gpio[24] = {};
    Esp32Encoder encoders[4] = {};
};

class Esp32Hal : public Hal<Esp32Hal> {
public:
    explicit constexpr Esp32Hal(const Esp32Pins& pins) : pins_(pins) {}

    /// Donanımı kurar; PWM'ler ve çıkışlar düşüktür. Uygulamanın init()'inden önce bir kez
    /// çağrılır.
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
    struct Counter {
        pcnt_unit_handle_t unit = nullptr;
        int last_count = 0;
        std::uint32_t ticks = 0;
    };

    void warn_unwired(const char* kind, int id);

    Esp32Pins pins_;
    Counter counters_[4];
    bool warned_ = false;
};

/// Uygulamayı `period_ms` aralıkla çalıştıran görevi açar ve döner; simülasyondaki karşılığı
/// halzebo.yaml'daki period_us'tur. Uygulama 1. çekirdekte tek başınadır; USB ve sistem işleri
/// 0. çekirdektedir. `app` ve kartı program boyunca yaşamalıdır.
template <class Application>
void run_app(Application& app, std::uint32_t period_ms, std::uint32_t stack_bytes = 4096)
{
    static TickType_t period;
    period = pdMS_TO_TICKS(period_ms);
    const auto task = [](void* argument) {
        auto& application = *static_cast<Application*>(argument);
        application.init();
        ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
        TickType_t wake = xTaskGetTickCount();
        for (;;) {
            xTaskDelayUntil(&wake, period);
            application.step();
            esp_task_wdt_reset();
        }
    };
    const BaseType_t created = xTaskCreatePinnedToCore(
        task, "app", stack_bytes, &app, configMAX_PRIORITIES - 2, nullptr, 1);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}

}  // namespace halzebo
