/// Testlerin MCU uygulaması: ilk 300 ms motoru tam gerilimle sürer, sonra frenler.
/// Seri porttan geleni geri yollar.

#include "halzebo/hal.h"

void app_init(void)
{
    hal_motor_set_duty(0, 0.0f);
}

void app_step(void)
{
    hal_motor_set_duty(0, hal_time_us() < 300000u ? 1.0f : 0.0f);

    uint8_t data[16];
    hal_serial_write(data, hal_serial_read(data, sizeof(data)));
}
