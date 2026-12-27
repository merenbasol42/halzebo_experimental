/// @file SPI.h
/// @brief Hiçbir aygıt takılı olmayan SPI hattı.
///
/// Yalnızca I2C kullanan birçok kitaplık da (Adafruit'inkiler gibi) SPI.h ister. SPI aygıtı simüle
/// edilemez: hattı kullanan sketch bir kez uyarılır ve boş hattaki gibi hep 0xFF okur.

#pragma once

#include <Arduino.h>

#include "api/HardwareSPI.h"

extern HardwareSPI& SPI;
