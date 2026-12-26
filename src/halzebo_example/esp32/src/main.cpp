/// @file main.cpp
/// @brief Uygulamanın ESP32-S3 girişi. Kablolama değişince yalnızca buradaki GPIO'lar değişir.

#include "app.hpp"
#include "halzebo/esp32_hal.hpp"

struct Board {
    halzebo::Esp32Hal hal{{
        .pwm = {4},
        .gpio = {halzebo::output(6), halzebo::output(7)},  // 0: motorun yönü, 1: LED
        .encoders = {{15, 16}},
    }};
};

static Board board;
static App app{board};

extern "C" void app_main()
{
    board.hal.begin();
    halzebo::run_app(app, 10);  // halzebo.yaml'daki period_us ile aynı
}
