/// @file bench_main.cpp
/// @brief MCU kodunun motorsuz deneme girişi: aynı uygulama ve EspHal, sanal tekerlekler.
///        BOOT düğmesi acil durdurma butonunun yerine geçer.

#include <cstdio>

#include "app.hpp"
#include "bench_robot.hpp"
#include "driver/usb_serial_jtag.h"
#include "esp_hal.hpp"
#include "pins.hpp"
#include "run_app.hpp"

namespace {

struct BenchBoard {
    tamr::EspHal hal;
    tamr::BenchRobot imu;
};

BenchBoard board;
tamr::App app{board};

}  // namespace

extern "C" void app_main()
{
    const int connected = tamr::BenchRobot::find_connected_pin();
    if (connected >= 0) {
        // Bağlı bir sürücüyü ya da sensörü zorlamamak için hiçbir pin sürülmez
        usb_serial_jtag_driver_config_t usb = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
        for (;;) {
            char text[80];
            const int size = std::snprintf(
                text, sizeof(text), "GPIO %d bagli gorunuyor, deneme baslatilmadi\r\n", connected);
            usb_serial_jtag_write_bytes(text, static_cast<std::size_t>(size), 0);
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    board.hal.begin();
    board.imu.begin();
    const gpio_num_t estop = tamr::pins::kGpio[ESTOP_PIN];
    ESP_ERROR_CHECK(gpio_set_pull_mode(estop, GPIO_PULLDOWN_ONLY));
    tamr::run_app(app);

    ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_0, GPIO_MODE_INPUT));
    ESP_ERROR_CHECK(gpio_set_pull_mode(GPIO_NUM_0, GPIO_PULLUP_ONLY));
    for (;;) {
        const bool pressed = gpio_get_level(GPIO_NUM_0) == 0;
        gpio_set_pull_mode(estop, pressed ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
