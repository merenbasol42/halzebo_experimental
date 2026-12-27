/// @file encoder.h
/// @brief Tekerlek enkoderlerinin sayacı. A, B'den önce yükselirken sayı artar.
///
/// En yüksek hızda iki enkoder saniyede 190 bin kenar üretir. Her kenarı bir kesmeyle saymak
/// koda süre bırakmaz; ESP32'de bunu PCNT donanımı yapar.

#pragma once

#include <stdint.h>

/// `wheel`: LEFT ya da RIGHT. setup()'ın başında, robot dururken çağrılır.
void encoderBegin(int wheel, uint8_t a, uint8_t b);

/// Açılıştan beri toplam tik; int32 sınırında başa sarar. En az 100 ms'de bir çağrılmalıdır.
int32_t encoderTicks(int wheel);
