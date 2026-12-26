/// @file host.h
/// @brief Gazebo eklentisi ile derlenmiş uygulama (.so) arasındaki bağlantı.
///
/// MCU kodu bunu görmez. Eklenti tabloyu, HALZEBO_APP'in (gazebo_hal.hpp) tanımladığı
/// halzebo_bind işleviyle verir; GazeboHal, HAL çağrılarını bu tabloya iletir.

#ifndef HALZEBO_HOST_H
#define HALZEBO_HOST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    void* context;  ///< Her çağrıya ilk argüman olarak verilir
    void (*pwm_write)(void* context, uint8_t channel, float duty);
    void (*gpio_write)(void* context, uint8_t pin, bool level);
    bool (*gpio_read)(void* context, uint8_t pin);
    int32_t (*encoder_ticks)(void* context, uint8_t encoder);
    uint32_t (*time_us)(void* context);
    size_t (*serial_read)(void* context, uint8_t* data, size_t size);
    size_t (*serial_write)(void* context, const uint8_t* data, size_t size);
} halzebo_host_t;

typedef struct {
    void (*init)(void);
    void (*step)(void);
    /// Kullanıcının simüle sensörlerini tazeler. `ecm`: gz::sim::EntityComponentManager*,
    /// `model`: robotun gz::sim::Entity numarası.
    void (*update)(void* ecm, uint64_t model);
} halzebo_app_t;

/// Yukarıdaki yapılardan biri değişirse addaki sayı burada ve HALZEBO_APP'te artırılır:
/// eski bir uygulama çökmek yerine anlaşılır bir hatayla reddedilir.
#define HALZEBO_BIND_SYMBOL "halzebo_bind_v2"
typedef halzebo_app_t (*halzebo_bind_t)(const halzebo_host_t* host);

#ifdef __cplusplus
}
#endif

#endif  // HALZEBO_HOST_H
