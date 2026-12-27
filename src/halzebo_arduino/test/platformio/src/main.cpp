// .ino'suz sketch: PlatformIO projelerindeki gibi src/, alt klasörü ve include/
#include <Arduino.h>

#include "led/blink.h"
#include "pins.h"

void setup() { pinMode(LED, OUTPUT); }

void loop() { blink(LED, 50); }
