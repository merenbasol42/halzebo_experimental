#include "encoder.h"

#include <Arduino.h>

#include "robot.h"

#if defined(ARDUINO_ARCH_ESP32)

#include <driver/pulse_cnt.h>

namespace {

// Sayaç 16 bittir; bu değere (iki yönde) ulaşınca donanım onu sıfırlar
constexpr int kLimit = 30000;
// Bundan kısa darbeler gürültüdür; en yüksek hızda iki kenarın arası 10 us'dir
constexpr uint32_t kFilterNs = 1000;

struct Encoder {
    pcnt_unit_handle_t unit;
    int last_count;
    uint32_t ticks;
};
Encoder encoders[2];

void addChannel(pcnt_unit_handle_t unit, int edge, int level, pcnt_channel_edge_action_t rising,
                pcnt_channel_edge_action_t falling)
{
    pcnt_chan_config_t config = {};
    config.edge_gpio_num = static_cast<decltype(config.edge_gpio_num)>(edge);
    config.level_gpio_num = static_cast<decltype(config.level_gpio_num)>(level);
    pcnt_channel_handle_t channel = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &config, &channel));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(channel, rising, falling));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(
        channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
}

}  // namespace

void encoderBegin(int wheel, uint8_t a, uint8_t b)
{
    pcnt_unit_config_t config = {};
    config.low_limit = -kLimit;
    config.high_limit = kLimit;
    pcnt_unit_handle_t unit = nullptr;
    ESP_ERROR_CHECK(pcnt_new_unit(&config, &unit));
    pcnt_glitch_filter_config_t filter = {};
    filter.max_glitch_ns = kFilterNs;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &filter));

    // Dörtlü çözme: A'nın da B'nin de her kenarı sayılır
    constexpr auto kUp = PCNT_CHANNEL_EDGE_ACTION_INCREASE;
    constexpr auto kDown = PCNT_CHANNEL_EDGE_ACTION_DECREASE;
    addChannel(unit, a, b, kDown, kUp);
    addChannel(unit, b, a, kUp, kDown);
    ESP_ERROR_CHECK(pcnt_unit_enable(unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
    ESP_ERROR_CHECK(pcnt_unit_start(unit));
    encoders[wheel] = {unit, 0, 0};
}

int32_t encoderTicks(int wheel)
{
    Encoder& encoder = encoders[wheel];
    int count = 0;
    pcnt_unit_get_count(encoder.unit, &count);
    // Sayaç ±kLimit'te sıfırlandığından fark, kLimit'in katı kadar şaşabilir
    int delta = count - encoder.last_count;
    while (delta > kLimit / 2) {
        delta -= kLimit;
    }
    while (delta < -kLimit / 2) {
        delta += kLimit;
    }
    encoder.last_count = count;
    encoder.ticks += static_cast<uint32_t>(delta);
    return static_cast<int32_t>(encoder.ticks);
}

#elif defined(ARDUINO_ARCH_GAZEBO)

// Simülasyonda donanım sayacı yoktur, kenarları kesmeler sayar. Kesme pini okumaz, seviyeyi
// kendisi izler: Halzebo'da her digitalRead 10 us sürer, bu enkoderde koda süre kalmazdı.
// Kenar kaçmadığı için seviye şaşmaz; gerçek kartta böyle yapmayın.

namespace {

struct Encoder {
    bool a;
    bool b;
    int32_t ticks;
};
Encoder encoders[2];

template <int kWheel>
void onA()
{
    Encoder& encoder = encoders[kWheel];
    encoder.a = !encoder.a;
    encoder.ticks += encoder.a != encoder.b ? 1 : -1;
}

template <int kWheel>
void onB()
{
    Encoder& encoder = encoders[kWheel];
    encoder.b = !encoder.b;
    encoder.ticks += encoder.a == encoder.b ? 1 : -1;
}

}  // namespace

void encoderBegin(int wheel, uint8_t a, uint8_t b)
{
    encoders[wheel] = {digitalRead(a) == HIGH, digitalRead(b) == HIGH, 0};
    attachInterrupt(digitalPinToInterrupt(a), wheel == LEFT ? onA<LEFT> : onA<RIGHT>, CHANGE);
    attachInterrupt(digitalPinToInterrupt(b), wheel == LEFT ? onB<LEFT> : onB<RIGHT>, CHANGE);
}

int32_t encoderTicks(int wheel) { return encoders[wheel].ticks; }

#else
#error "Bu kart için enkoder sayacı yazılmadı: encoder.cpp"
#endif
