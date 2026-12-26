#include "esp_hal.hpp"

#include <cmath>
#include <initializer_list>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "pins.hpp"

namespace tamr {
namespace {

constexpr std::uint32_t kPwmFrequency = 20'000;  // insan kulağının üstünde
constexpr auto kPwmResolution = LEDC_TIMER_11_BIT;
constexpr float kPwmMax = 1 << 11;

// Sayaç bu değere (iki yönde) ulaşınca donanım onu sıfırlar
constexpr int kEncoderLimit = 30'000;
// Bundan kısa darbeler gürültüdür; en hızlı tekerlekte iki kenarın arası 7 us
constexpr std::uint32_t kEncoderFilterNs = 1'000;

pcnt_unit_handle_t make_encoder(const pins::EncoderPins& encoder)
{
    pcnt_unit_config_t unit_config{};
    unit_config.low_limit = -kEncoderLimit;
    unit_config.high_limit = kEncoderLimit;
    pcnt_unit_handle_t unit = nullptr;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &unit));

    pcnt_glitch_filter_config_t filter{};
    filter.max_glitch_ns = kEncoderFilterNs;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &filter));

    // Dörtlü çözme: A'nın da B'nin de her kenarı sayılır
    const auto add_channel = [unit](gpio_num_t edge, gpio_num_t level, auto rising, auto falling) {
        pcnt_chan_config_t config{};
        config.edge_gpio_num = edge;
        config.level_gpio_num = level;
        pcnt_channel_handle_t channel = nullptr;
        ESP_ERROR_CHECK(pcnt_new_channel(unit, &config, &channel));
        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(channel, rising, falling));
        ESP_ERROR_CHECK(pcnt_channel_set_level_action(
            channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    };
    constexpr auto kUp = PCNT_CHANNEL_EDGE_ACTION_INCREASE;
    constexpr auto kDown = PCNT_CHANNEL_EDGE_ACTION_DECREASE;
    add_channel(encoder.a, encoder.b, kDown, kUp);
    add_channel(encoder.b, encoder.a, kUp, kDown);

    ESP_ERROR_CHECK(pcnt_unit_enable(unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
    ESP_ERROR_CHECK(pcnt_unit_start(unit));
    return unit;
}

}  // namespace

void EspHal::begin()
{
    ledc_timer_config_t timer{};
    timer.speed_mode = LEDC_LOW_SPEED_MODE;
    timer.duty_resolution = kPwmResolution;
    timer.timer_num = LEDC_TIMER_0;
    timer.freq_hz = kPwmFrequency;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    for (int channel = 0; channel < 2; ++channel) {
        ledc_channel_config_t config{};
        config.gpio_num = pins::kPwm[channel];
        config.speed_mode = LEDC_LOW_SPEED_MODE;
        config.channel = static_cast<ledc_channel_t>(channel);
        config.timer_sel = LEDC_TIMER_0;
        config.duty = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&config));
    }

    for (const int pin : {LEFT_DIR_PIN, RIGHT_DIR_PIN}) {
        ESP_ERROR_CHECK(gpio_set_direction(pins::kGpio[pin], GPIO_MODE_OUTPUT));
    }
    // Buton normalde kapalıdır ve pini toprağa çeker; basınca ya da kablo kopunca pin yükselir
    ESP_ERROR_CHECK(gpio_set_direction(pins::kGpio[ESTOP_PIN], GPIO_MODE_INPUT));
    ESP_ERROR_CHECK(gpio_set_pull_mode(pins::kGpio[ESTOP_PIN], GPIO_PULLUP_ONLY));

    for (const int encoder : {LEFT, RIGHT}) {
        encoders_[encoder].unit = make_encoder(pins::kEncoder[encoder]);
    }

    usb_serial_jtag_driver_config_t usb{};
    usb.tx_buffer_size = 1024;
    usb.rx_buffer_size = 1024;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
}

void EspHal::pwm_write_impl(std::uint8_t channel, float duty)
{
    const float clamped = std::fmin(std::fmax(duty, 0.0f), 1.0f);
    const auto id = static_cast<ledc_channel_t>(channel);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, id, static_cast<std::uint32_t>(clamped * kPwmMax + 0.5f));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, id);
}

void EspHal::gpio_write_impl(std::uint8_t pin, bool level)
{
    gpio_set_level(pins::kGpio[pin], level);
}

bool EspHal::gpio_read_impl(std::uint8_t pin) { return gpio_get_level(pins::kGpio[pin]) != 0; }

std::int32_t EspHal::encoder_ticks_impl(std::uint8_t encoder)
{
    Encoder& state = encoders_[encoder];
    int count = 0;
    pcnt_unit_get_count(state.unit, &count);
    // Sayaç ±kEncoderLimit'te sıfırlandığından fark, kEncoderLimit'in katı kadar şaşabilir
    int delta = count - state.last_count;
    while (delta > kEncoderLimit / 2) {
        delta -= kEncoderLimit;
    }
    while (delta < -kEncoderLimit / 2) {
        delta += kEncoderLimit;
    }
    state.last_count = count;
    state.ticks += static_cast<std::uint32_t>(delta);
    return static_cast<std::int32_t>(state.ticks);
}

std::uint32_t EspHal::time_us_impl() { return static_cast<std::uint32_t>(esp_timer_get_time()); }

std::size_t EspHal::serial_read_impl(std::uint8_t* data, std::size_t size)
{
    const int count = usb_serial_jtag_read_bytes(data, size, 0);
    return count > 0 ? static_cast<std::size_t>(count) : 0;
}

std::size_t EspHal::serial_write_impl(const std::uint8_t* data, std::size_t size)
{
    const int count = usb_serial_jtag_write_bytes(data, size, 0);
    return count > 0 ? static_cast<std::size_t>(count) : 0;
}

}  // namespace tamr
