/// @file util/delay.h
/// @brief avr-libc'nin bekleme işlevleri; bazı kitaplıklar delay() yerine bunları çağırır.

#pragma once

#include <Arduino.h>

inline void _delay_us(double us) { delayMicroseconds(static_cast<unsigned int>(us + 0.5)); }
inline void _delay_ms(double ms) { _delay_us(ms * 1000.0); }
