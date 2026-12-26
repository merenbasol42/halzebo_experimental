/// @file host.h
/// @brief Gazebo eklentisi ile derlenmiş uygulama (.so) arasındaki bağlantı.
///
/// MCU kodu bunu görmez. halzebo_add_app(), uygulamaya hal.h'deki işlevleri bu tabloya
/// yönlendiren halzebo_host.c dosyasını ekler; eklenti tabloyu halzebo_bind ile verir.

#ifndef HALZEBO_HOST_H
#define HALZEBO_HOST_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    void* context;  ///< Her çağrıya ilk argüman olarak verilir
    void (*motor_set_duty)(void* context, uint8_t motor, float duty);
    int32_t (*encoder_ticks)(void* context, uint8_t encoder);
    uint32_t (*time_us)(void* context);
    size_t (*serial_read)(void* context, uint8_t* data, size_t size);
    size_t (*serial_write)(void* context, const uint8_t* data, size_t size);
} halzebo_host_t;

typedef struct {
    void (*init)(void);
    void (*step)(void);
} halzebo_app_t;

/// Yukarıdaki yapılardan biri değişirse addaki sayı artırılır: eski bir uygulama
/// çökmek yerine anlaşılır bir hatayla reddedilir.
#define HALZEBO_BIND_SYMBOL "halzebo_bind_v1"
typedef halzebo_app_t (*halzebo_bind_t)(const halzebo_host_t* host);

#ifdef __cplusplus
}
#endif

#endif  // HALZEBO_HOST_H
