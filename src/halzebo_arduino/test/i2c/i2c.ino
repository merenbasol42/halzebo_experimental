// test_i2c.cc'nin sketch'i. Seri porttan gelen tek harflik komutla bir denemeyi başlatır.
#include <SPI.h>
#include <Wire.h>

const int CHIP = 0x48;
const int ECHO = 0x50;

void setup() {
  Serial.begin(115200);
  report("hatsiz", probe(CHIP));  // Wire.begin()'den önce
  Wire.begin();
  Wire.setClock(400000);
}

void loop() {
  while (Serial.available() == 0) {
  }
  runCommand(Serial.read());
}

void runCommand(int command) {
  switch (command) {
    case 'r':
      select(CHIP, 0x0F);
      report("istenen", Wire.requestFrom(CHIP, 3, true));
      report("kimlik", Wire.read());
      report("deger", (int16_t)(Wire.read() << 8 | Wire.read()));
      report("bitti", Wire.read());
      break;
    case 'w':  // art arda iki yazmaca yazar
      Wire.beginTransmission(CHIP);
      Wire.write(0x20);
      Wire.write(7);
      Wire.write(8);
      report("yazma", Wire.endTransmission());
      select(CHIP, 0x20);
      Wire.requestFrom(CHIP, 2);
      report("ilk", Wire.read());
      report("ikinci", Wire.read());
      break;
    case 'x':  // yazınca sıfırlayan, okununca silinen yazmaçlar
      Wire.beginTransmission(CHIP);
      Wire.write(0x30);
      Wire.write(1);
      Wire.endTransmission();
      report("sifir", readByte(CHIP, 0x20));
      report("bayrak", readByte(CHIP, 0x31));
      report("bayrak", readByte(CHIP, 0x31));
      break;
    case 'u':  // çipte olmayan yazmaç
      report("bos", readByte(CHIP, 0x77));
      report("bos", readByte(CHIP, 0x77));
      break;
    case 'e': {
      char text[4] = "";
      Wire.beginTransmission(ECHO);
      Wire.print("abc");
      report("yazma", Wire.endTransmission());
      Wire.requestFrom(ECHO, 3);
      Wire.readBytes(text, 3);
      Serial.println(text);
      Wire.beginTransmission(ECHO);
      Wire.write(0);  // bu aygıt sıfırı kabul etmez
      report("ret", Wire.endTransmission());
      break;
    }
    case 'n':
      report("yok", probe(0x10));
      report("yok", probe(0x11));
      report("istenen", Wire.requestFrom(0x10, 1));
      break;
    case 'o':
      Wire.beginTransmission(ECHO);
      for (int i = 0; i < 33; ++i) {
        Wire.write('.');
      }
      report("tasma", Wire.endTransmission());
      report("istenen", Wire.requestFrom(ECHO, 40));
      break;
    case 's':  // SPI'ya aygıt takılamaz
      report("bos", SPI.transfer(1));
      report("bos", SPI.transfer(1));
      break;
    case 't':  // 100 kHz'de 137 bit
      Wire.setClock(100000);
      const unsigned long start = micros();
      Wire.requestFrom(CHIP, 14);
      const unsigned long elapsed = micros() - start;
      Wire.setClock(400000);
      report("sure", elapsed);
      break;
  }
}

byte probe(int address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

void select(int address, int number) {
  Wire.beginTransmission(address);
  Wire.write(number);
  Wire.endTransmission(false);
}

int readByte(int address, int number) {
  select(address, number);
  Wire.requestFrom(address, 1);
  return Wire.read();
}

void report(const char* name, long value) {
  Serial.print(name);
  Serial.print(' ');
  Serial.println(value);
}
