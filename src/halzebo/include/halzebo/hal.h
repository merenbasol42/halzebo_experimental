/// @file hal.h
/// @brief MCU uygulama kodunun donanıma baktığı tek yer.
///
/// Uygulama yalnızca bu başlığı içerir; arkasında gerçek kart mı, Gazebo mu, yoksa bir
/// test mi olduğunu bilmez. Bilerek sade C: heap, ROS, Gazebo ve işletim sistemi yoktur.
///
/// Motor ve enkoder numaraları kablolamadır: simülasyonda halzebo.yaml içindeki sıra,
/// gerçek kartta pin eşlemesi belirler.

#ifndef HALZEBO_HAL_H
#define HALZEBO_HAL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// --- Donanımın sunduğu, uygulamanın çağırdığı ---

/// Motor sürücüsüne uygulanan doluluk oranı: -1 (tam geri) .. 1 (tam ileri).
/// 0'da motor uçları kısa devredir, yani motor frenler.
void hal_motor_set_duty(uint8_t motor, float duty);

/// Enkoderin toplam tik sayısı. int32 sınırında başa sarar; farkı uint32 ile alın.
int32_t hal_encoder_ticks(uint8_t encoder);

/// Açılıştan beri geçen süre (mikrosaniye). Yaklaşık 71 dakikada bir başa sarar.
uint32_t hal_time_us(void);

/// Seri porttan, beklemeden, en çok `size` bayt okur. Okunan bayt sayısını döndürür.
size_t hal_serial_read(uint8_t* data, size_t size);

/// Seri porta, beklemeden yazar. Yazılan bayt sayısını döndürür; yer yoksa eksik olabilir.
size_t hal_serial_write(const uint8_t* data, size_t size);

// --- Uygulamanın sunduğu, donanımın çağırdığı ---

/// Açılışta bir kez.
void app_init(void);

/// Sabit aralıklarla (gerçek kartta zamanlayıcı). İşini bitirip dönmelidir; içinde
/// beklemek ya da sonsuz döngü kurmak simülasyonu durdurur.
void app_step(void);

#ifdef __cplusplus
}
#endif

#endif  // HALZEBO_HAL_H
