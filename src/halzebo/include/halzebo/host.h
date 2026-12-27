/// @file host.h
/// @brief Gazebo eklentisi ile derlenmiş uygulama (.so) arasındaki bağlantı.
///
/// MCU kodu bunu görmez. Uygulama HALZEBO_BIND adlı işlevi dışa açar, eklenti tabloyu ona verir.
/// O işlevi GazeboHal için HALZEBO_APP (gazebo_hal.hpp), Arduino için halzebo_arduino yazar.

#ifndef HALZEBO_HOST_H
#define HALZEBO_HOST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// Bir numaranın halzebo.yaml'da neye bağlı olduğu; pin_uses bunların birleşimini döndürür
enum {
    HALZEBO_PIN_PWM = 1,     ///< `motors` altındaki `pwm`
    HALZEBO_PIN_OUTPUT = 2,  ///< `motors` altındaki `dir` ya da `outputs`
    HALZEBO_PIN_INPUT = 4    ///< `inputs`
};

typedef struct {
    void* context;       ///< Her çağrıya ilk argüman olarak verilir
    uint32_t period_us;  ///< step() aralığı
    void (*pwm_write)(void* context, uint8_t channel, float duty);
    void (*gpio_write)(void* context, uint8_t pin, bool level);
    bool (*gpio_read)(void* context, uint8_t pin);
    int32_t (*encoder_ticks)(void* context, uint8_t encoder);
    uint32_t (*time_us)(void* context);
    size_t (*serial_read)(void* context, uint8_t* data, size_t size);
    size_t (*serial_write)(void* context, const uint8_t* data, size_t size);
    uint8_t (*pin_uses)(void* context, uint8_t number);
    /// Enkoderin A ve B uçlarının pinleri. Yapılandırmada yazılmamışsa ikisi aynıdır (0);
    /// öyle bir enkoder yoksa false döner.
    bool (*encoder_pins)(void* context, uint8_t encoder, uint8_t* a, uint8_t* b);
} halzebo_host_t;

typedef struct {
    void (*init)(void);
    void (*step)(void);
    /// Kullanıcının simüle sensörlerini tazeler. `ecm`: gz::sim::EntityComponentManager*,
    /// `model`: robotun gz::sim::Entity numarası.
    void (*update)(void* ecm, uint64_t model);
    /// Açılışta, model dosyasındaki her <component> için: `type` türünden bir komponent kurar.
    /// `sdf`: o eleman, const sdf::Element*.
    void (*add_component)(const char* type, const void* sdf, uint64_t model, void* ecm);
    /// Komponentlerden sonra ve ilk update()'ten önce bir kez: kablolamayı denetler.
    void (*check_wiring)(void);
    /// Her fizik adımında bir kez, varsa o adımdaki init() ve step()'ten önce: komponentleri işletir.
    void (*update_components)(void* ecm);
} halzebo_app_t;

/// Yukarıdaki yapılardan biri değişirse addaki sayı artırılır: eski bir uygulama çökmek
/// yerine anlaşılır bir hatayla reddedilir.
#define HALZEBO_BIND halzebo_bind_v4
#define HALZEBO_STRING_(name) #name
#define HALZEBO_STRING(name) HALZEBO_STRING_(name)
#define HALZEBO_BIND_SYMBOL HALZEBO_STRING(HALZEBO_BIND)
typedef halzebo_app_t (*halzebo_bind_t)(const halzebo_host_t* host);

#ifdef __cplusplus
}
#endif

#endif  // HALZEBO_HOST_H
