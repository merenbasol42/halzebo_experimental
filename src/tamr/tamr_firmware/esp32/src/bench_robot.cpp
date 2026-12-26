#include "bench_robot.hpp"

#include <initializer_list>

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "pins.hpp"
#include "soc/gpio_struct.h"

namespace tamr {
namespace {

// Motor, tamr_firmware/config/halzebo.yaml'daki gibidir
constexpr double kStallTorque = 2.0;  // Nm
constexpr double kInertia = 0.0186;   // robotun bir tekerleğe düşen payı, kg m²
constexpr double kTimeConstant = kInertia * NO_LOAD_SPEED / kStallTorque;

// PWM periyodunun (50 us) tam böleni değildir: örnekler dalganın her yerine düşer
constexpr std::uint32_t kPeriodTenthsUs = 81;
constexpr double kPeriod = kPeriodTenthsUs * 1e-7;

// Kesmede float kullanılamaz: hız, adım başına tik olarak 40 bit kesirli tamsayıdır
constexpr std::int64_t kOneTick = std::int64_t{1} << 40;
constexpr double kTicksPerStep = TICKS_PER_REV / (2.0 * 3.14159265358979) * kPeriod;  // rad/s başına
constexpr auto kNoLoadRate =
    static_cast<std::int64_t>(NO_LOAD_SPEED * kTicksPerStep * static_cast<double>(kOneTick));
constexpr auto kResponse = static_cast<std::int64_t>(kPeriod / kTimeConstant * 4294967296.0);

struct Wheel {
    std::uint32_t pwm;
    std::uint32_t dir;
    std::uint32_t a;
    std::uint32_t b;
    std::int64_t rate;
    std::int64_t fraction;
    std::uint32_t ticks;
    volatile std::int32_t rate_q20;  // read() için: 32 bit, bölünmeden okunur
};

constexpr std::uint32_t mask(gpio_num_t pin) { return std::uint32_t{1} << pin; }

DRAM_ATTR Wheel wheels[2] = {
    {mask(kPins.pwm[LEFT]), mask(kPins.gpio[LEFT_DIR_PIN].pin), mask(kPins.encoders[LEFT].a),
     mask(kPins.encoders[LEFT].b), 0, 0, 0, 0},
    {mask(kPins.pwm[RIGHT]), mask(kPins.gpio[RIGHT_DIR_PIN].pin), mask(kPins.encoders[RIGHT].a),
     mask(kPins.encoders[RIGHT].b), 0, 0, 0, 0},
};

bool IRAM_ATTR on_step(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*)
{
    const std::uint32_t levels = GPIO.in;
    std::uint32_t high = 0;
    std::uint32_t low = 0;
    for (Wheel& wheel : wheels) {
        std::int64_t drive = 0;  // PWM düşükken sürücü frenler
        if (levels & wheel.pwm) {
            drive = (levels & wheel.dir) ? kNoLoadRate : -kNoLoadRate;
        }
        wheel.rate += ((drive - wheel.rate) * kResponse) >> 32;
        wheel.rate_q20 = static_cast<std::int32_t>(wheel.rate >> 20);
        wheel.fraction += wheel.rate;
        if (wheel.fraction >= kOneTick) {
            wheel.fraction -= kOneTick;
            ++wheel.ticks;
        } else if (wheel.fraction < 0) {
            wheel.fraction += kOneTick;
            --wheel.ticks;
        }
        const std::uint32_t phase = wheel.ticks & 3u;  // A: 0110, B: 0011
        ((phase == 1u || phase == 2u) ? high : low) |= wheel.a;
        ((phase >= 2u) ? high : low) |= wheel.b;
    }
    GPIO.out_w1ts = high;
    GPIO.out_w1tc = low;
    return false;
}

float speed(int wheel)
{
    return static_cast<float>(wheels[wheel].rate_q20) /
           static_cast<float>(kTicksPerStep * (1 << 20));
}

}  // namespace

int BenchRobot::find_connected_pin()
{
    const gpio_num_t used[] = {
        kPins.pwm[0],      kPins.pwm[1],      kPins.gpio[0].pin,   kPins.gpio[1].pin,
        kPins.gpio[2].pin, kPins.encoders[0].a, kPins.encoders[0].b, kPins.encoders[1].a,
        kPins.encoders[1].b,
    };
    for (const gpio_num_t pin : used) {
        ESP_ERROR_CHECK(gpio_reset_pin(pin));
        ESP_ERROR_CHECK(gpio_set_direction(pin, GPIO_MODE_INPUT));
        for (const int level : {1, 0, 1, 0}) {
            gpio_set_pull_mode(pin, level ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
            esp_rom_delay_us(1000);
            if (gpio_get_level(pin) != level) {
                return pin;
            }
        }
        gpio_set_pull_mode(pin, GPIO_FLOATING);
    }
    return -1;
}

void BenchRobot::begin()
{
    for (const int wheel : {LEFT, RIGHT}) {
        // Çıkışlar aynı zamanda okunabilsin; gpio_set_direction LEDC'nin bağlantısını koparırdı
        ESP_ERROR_CHECK(gpio_input_enable(kPins.pwm[wheel]));
        ESP_ERROR_CHECK(gpio_input_enable(kPins.gpio[wheel].pin));
        ESP_ERROR_CHECK(gpio_set_direction(kPins.encoders[wheel].a, GPIO_MODE_INPUT_OUTPUT));
        ESP_ERROR_CHECK(gpio_set_direction(kPins.encoders[wheel].b, GPIO_MODE_INPUT_OUTPUT));
    }

    gptimer_config_t config{};
    config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    config.direction = GPTIMER_COUNT_UP;
    config.resolution_hz = 10'000'000;
    gptimer_handle_t timer = nullptr;
    ESP_ERROR_CHECK(gptimer_new_timer(&config, &timer));
    gptimer_event_callbacks_t callbacks{};
    callbacks.on_alarm = on_step;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &callbacks, nullptr));
    gptimer_alarm_config_t alarm{};
    alarm.alarm_count = kPeriodTenthsUs;
    alarm.flags.auto_reload_on_alarm = true;
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));
}

halzebo::ImuSample BenchRobot::read() const
{
    halzebo::ImuSample sample;
    sample.angular_velocity.z = (speed(RIGHT) - speed(LEFT)) * WHEEL_RADIUS / WHEEL_SEPARATION;
    sample.acceleration.z = 9.81f;
    return sample;
}

}  // namespace tamr
