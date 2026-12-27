// AS5600'ün açısını 100 ms'de bir yazar
#include <Wire.h>

const int AS5600 = 0x36;

void setup() {
  Serial.begin(115200);
  Wire.begin();
}

void loop() {
  const unsigned long now = millis();
  const int raw = readRegister(0x0C, 2);
  const int angle = readRegister(0x0E, 2);
  const int status = readRegister(0x0B, 1);
  Serial.print("ms ");
  Serial.print(now);
  Serial.print("  ham ");
  Serial.print(raw);
  Serial.print("  aci ");
  Serial.print(angle);
  Serial.print("  miknatis ");
  Serial.println(status >> 5 & 1);
  delay(100);
}

int readRegister(int number, int size) {
  Wire.beginTransmission(AS5600);
  Wire.write(number);
  Wire.endTransmission(false);
  Wire.requestFrom(AS5600, size);
  int value = 0;
  while (Wire.available()) {
    value = value << 8 | Wire.read();
  }
  return value;
}
