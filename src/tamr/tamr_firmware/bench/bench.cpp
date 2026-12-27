/// @file bench.cpp
/// @brief Motorsuz deneme için sanal tekerlekler: motor sürücüsünün göreceği PWM ve yön pinlerini
///        okur, enkoderin üreteceği A/B dalgasını enkoder pinlerine basar.
///
/// Sketch bunu bilmez: sinyaller gerçek pinlerden geçer, dışarıdan kablo gerekmez. Bu dosya
/// imu.cpp'nin yerine derlenir (platformio.ini), çünkü kartta MPU6050 da yoktur: jiroskobun
/// ölçümünü tekerleklerin hızından hesaplar. BOOT düğmesi acil durdurma butonunun yerine geçer.

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/gptimer.h>
#include <soc/gpio_struct.h>

#include "imu.h"
#include "robot.h"

namespace {

// Motor, tamr_description/urdf/gazebo.xacro'daki gibidir
constexpr double kStallTorque = 2.0;  // Nm
constexpr double kInertia = 0.0186;   // robotun bir tekerleğe düşen payı, kg m²
constexpr double kTimeConstant = kInertia * NO_LOAD_SPEED / kStallTorque;

// PWM periyodunun (50 us) tam böleni değildir: örnekler dalganın her yerine düşer
constexpr uint32_t kPeriodTenthsUs = 81;
constexpr double kPeriod = kPeriodTenthsUs * 1e-7;

// Kesmede float kullanılamaz: hız, adım başına tik olarak 40 bit kesirli tamsayıdır
constexpr int64_t kOneTick = int64_t{1} << 40;
constexpr double kTicksPerStep = TICKS_PER_REV / (2.0 * 3.14159265358979) * kPeriod;  // rad/s başına
constexpr auto kNoLoadRate =
    static_cast<int64_t>(NO_LOAD_SPEED * kTicksPerStep * static_cast<double>(kOneTick));
constexpr auto kResponse = static_cast<int64_t>(kPeriod / kTimeConstant * 4294967296.0);

struct Wheel {
    uint32_t pwm;
    uint32_t dir;
    uint32_t a;
    uint32_t b;
    int64_t rate;
    int64_t fraction;
    uint32_t ticks;
    volatile int32_t rate_q20;  // imuRead() için: 32 bit, bölünmeden okunur
};

constexpr uint32_t mask(int pin) { return uint32_t{1} << pin; }

DRAM_ATTR Wheel wheels[2] = {
    {mask(PWM_PINS[LEFT]), mask(DIR_PINS[LEFT]), mask(ENCODER_A_PINS[LEFT]),
     mask(ENCODER_B_PINS[LEFT]), 0, 0, 0, 0},
    {mask(PWM_PINS[RIGHT]), mask(DIR_PINS[RIGHT]), mask(ENCODER_A_PINS[RIGHT]),
     mask(ENCODER_B_PINS[RIGHT]), 0, 0, 0, 0},
};

bool IRAM_ATTR on_step(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*)
{
    const uint32_t levels = GPIO.in;
    uint32_t high = 0;
    uint32_t low = 0;
    for (Wheel& wheel : wheels) {
        int64_t drive = 0;  // PWM düşükken sürücü frenler
        if (levels & wheel.pwm) {
            drive = (levels & wheel.dir) ? kNoLoadRate : -kNoLoadRate;
        }
        wheel.rate += ((drive - wheel.rate) * kResponse) >> 32;
        wheel.rate_q20 = static_cast<int32_t>(wheel.rate >> 20);
        wheel.fraction += wheel.rate;
        if (wheel.fraction >= kOneTick) {
            wheel.fraction -= kOneTick;
            ++wheel.ticks;
        } else if (wheel.fraction < 0) {
            wheel.fraction += kOneTick;
            --wheel.ticks;
        }
        const uint32_t phase = wheel.ticks & 3u;  // A: 0110, B: 0011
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

void startWheels()
{
    for (const int wheel : {LEFT, RIGHT}) {
        // Çıkışlar aynı zamanda okunabilsin; pinMode LEDC'nin bağlantısını koparırdı
        for (const int pin : {PWM_PINS[wheel], DIR_PINS[wheel]}) {
            ESP_ERROR_CHECK(gpio_input_enable(static_cast<gpio_num_t>(pin)));
        }
        for (const int pin : {ENCODER_A_PINS[wheel], ENCODER_B_PINS[wheel]}) {
            ESP_ERROR_CHECK(
                gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_INPUT_OUTPUT));
        }
    }

    gptimer_config_t config = {};
    config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    config.direction = GPTIMER_COUNT_UP;
    config.resolution_hz = 10000000;
    gptimer_handle_t timer = nullptr;
    ESP_ERROR_CHECK(gptimer_new_timer(&config, &timer));
    gptimer_event_callbacks_t callbacks = {};
    callbacks.on_alarm = on_step;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &callbacks, nullptr));
    gptimer_alarm_config_t alarm = {};
    alarm.alarm_count = kPeriodTenthsUs;
    alarm.flags.auto_reload_on_alarm = true;
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));
}

/// Basılı değilken pini, normalde kapalı buton gibi toprağa çeker.
void followBootButton(void*)
{
    pinMode(BOOT_PIN, INPUT_PULLUP);
    for (;;) {
        const bool pressed = digitalRead(BOOT_PIN) == LOW;
        gpio_set_pull_mode(static_cast<gpio_num_t>(ESTOP_PIN),
                           pressed ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
        delay(20);
    }
}

/// Bir şey bağlı olan ilk pin; hepsi boştaysa -1. Boştaki pin dahili dirence uyar.
int findConnectedPin()
{
    const int used[] = {
        PWM_PINS[LEFT],       PWM_PINS[RIGHT],       DIR_PINS[LEFT],
        DIR_PINS[RIGHT],      ENCODER_A_PINS[LEFT],  ENCODER_A_PINS[RIGHT],
        ENCODER_B_PINS[LEFT], ENCODER_B_PINS[RIGHT], ESTOP_PIN,
    };
    for (const int pin : used) {
        for (const int level : {HIGH, LOW, HIGH, LOW}) {
            pinMode(pin, level == HIGH ? INPUT_PULLUP : INPUT_PULLDOWN);
            delayMicroseconds(1000);
            if (digitalRead(pin) != level) {
                return pin;
            }
        }
        pinMode(pin, INPUT);
    }
    return -1;
}

}  // namespace

/// Arduino çekirdeği setup()'tan önce çağırır. Bağlı bir sürücüyü ya da sensörü zorlamamak için
/// sketch başlamadan durulur.
void initVariant()
{
    const int pin = findConnectedPin();
    if (pin < 0) {
        return;
    }
    Serial.begin(115200);
    for (;;) {
        Serial.printf("GPIO %d bagli gorunuyor, deneme baslatilmadi\r\n", pin);
        delay(1000);
    }
}

/// setup()'ın sonunda, pinler kurulduktan sonra çağrılır.
bool imuBegin()
{
    startWheels();
    xTaskCreatePinnedToCore(followBootButton, "boot", 2048, nullptr, 1, nullptr, 0);
    return true;
}

bool imuRead(ImuSample& sample)
{
    sample = {};
    sample.angular_velocity[2] = (speed(RIGHT) - speed(LEFT)) * WHEEL_RADIUS / WHEEL_SEPARATION;
    sample.acceleration[2] = 9.81f;
    return true;
}
