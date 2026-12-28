/// @file host.h
/// @brief Gazebo eklentisi ile derlenmiş kart kodu (.so) arasındaki bağlantı.
///
/// Sketch ve komponentler bunu görmez. Kart kodu HALZEBO_BIND adlı işlevi dışa açar, eklenti
/// tabloyu ona verir. O işlevi halzebo_arduino yazar (core.cpp).

#ifndef HALZEBO_HOST_H
#define HALZEBO_HOST_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// Eklentinin kart koduna verdikleri
typedef struct {
    void* context;       ///< Her çağrıya ilk argüman olarak verilir
    uint32_t period_us;  ///< step() aralığı
    uint32_t (*time_us)(void* context);
    size_t (*serial_read)(void* context, uint8_t* data, size_t size);
    size_t (*serial_write)(void* context, const uint8_t* data, size_t size);
} halzebo_host_t;

/// Kart kodunun eklentiye verdikleri
typedef struct {
    void (*init)(void);
    void (*step)(void);
    /// Açılışta, model dosyasındaki her <component> için: `type` türünden bir komponent kurar.
    /// `sdf`: o eleman, const sdf::Element*. `model`: robotun gz::sim::Entity numarası.
    /// `ecm`: gz::sim::EntityComponentManager*.
    void (*add_component)(const char* type, const void* sdf, uint64_t model, void* ecm);
    /// Son add_component'ten sonra bir kez: bundan sonra pin takılamaz.
    void (*finish_components)(void);
    /// Her fizik adımında bir kez, varsa o adımdaki init() ve step()'ten önce: komponentleri işletir.
    void (*update_components)(void* ecm);
} halzebo_app_t;

/// Yukarıdaki yapılardan biri değişirse addaki sayı artırılır: eski bir uygulama çökmek
/// yerine anlaşılır bir hatayla reddedilir.
#define HALZEBO_BIND halzebo_bind_v5
#define HALZEBO_STRING_(name) #name
#define HALZEBO_STRING(name) HALZEBO_STRING_(name)
#define HALZEBO_BIND_SYMBOL HALZEBO_STRING(HALZEBO_BIND)
typedef halzebo_app_t (*halzebo_bind_t)(const halzebo_host_t* host);

#ifdef __cplusplus
}
#endif

#endif  // HALZEBO_HOST_H
