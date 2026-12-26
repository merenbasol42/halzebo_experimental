/// @file halzebo_host.c
/// @brief hal.h'nin simülasyon karşılığı. halzebo_add_app() her uygulamaya bunu ekler.

#include "halzebo/hal.h"
#include "halzebo/host.h"

static halzebo_host_t host;

void hal_motor_set_duty(uint8_t motor, float duty)
{
    host.motor_set_duty(host.context, motor, duty);
}

int32_t hal_encoder_ticks(uint8_t encoder)
{
    return host.encoder_ticks(host.context, encoder);
}

uint32_t hal_time_us(void)
{
    return host.time_us(host.context);
}

size_t hal_serial_read(uint8_t* data, size_t size)
{
    return host.serial_read(host.context, data, size);
}

size_t hal_serial_write(const uint8_t* data, size_t size)
{
    return host.serial_write(host.context, data, size);
}

// Uygulamanın dışarı açtığı tek ad
__attribute__((visibility("default"))) halzebo_app_t halzebo_bind_v1(const halzebo_host_t* new_host);

halzebo_app_t halzebo_bind_v1(const halzebo_host_t* new_host)
{
    host = *new_host;
    const halzebo_app_t app = {app_init, app_step};
    return app;
}
