/// @file main.cpp
/// @brief MCU kodunun ESP32-S3 girişi, gerçek robot için.

#include "app.hpp"
#include "esp_hal.hpp"
#include "run_app.hpp"

namespace {

/// IMU henüz seçilmedi. Takılınca yerine onun sınıfı yazılır; o zamana kadar odometri
/// `use_imu: false` ile (tamr_base/config/base.yaml) dönüşü tekerleklerden hesaplamalıdır.
struct NoImu {
    halzebo::ImuSample read() const { return {}; }
};

struct EspBoard {
    tamr::EspHal hal;
    NoImu imu;
};

EspBoard board;
tamr::App app{board};

}  // namespace

extern "C" void app_main()
{
    board.hal.begin();
    tamr::run_app(app);
}
