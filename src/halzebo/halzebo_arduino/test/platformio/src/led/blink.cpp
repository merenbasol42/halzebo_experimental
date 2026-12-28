#include "blink.h"

#include <Arduino.h>

void blink(int pin, int milliseconds) {
  digitalWrite(pin, HIGH);
  delay(milliseconds);
  digitalWrite(pin, LOW);
  delay(milliseconds);
}
