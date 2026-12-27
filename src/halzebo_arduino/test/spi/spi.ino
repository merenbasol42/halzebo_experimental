// test_spi.cc'nin sketch'i. Seri porttan gelen tek harflik komutla bir denemeyi başlatır.
#include <SPI.h>

const int SENSOR = 10;
const int DELAY = 11;
const int READ = 0x80;

SPISettings settings(1000000, MSBFIRST, SPI_MODE0);
SPISettings mode1(1000000, MSBFIRST, SPI_MODE1);

void setup() {
  Serial.begin(115200);
  pinMode(SENSOR, OUTPUT);
  pinMode(DELAY, OUTPUT);
}

void loop() {
  while (Serial.available() == 0) {
  }
  runCommand(Serial.read());
}

void runCommand(int command) {
  switch (command) {
    case 'h':
      report("hatsiz", readRegister(0x0F));
      break;
    case 'i':
      SPI.begin();
      break;
    case 'r':
      report("kimlik", readRegister(0x0F));
      break;
    case 'w':  // art arda iki yazmaca yazar
      select(SENSOR, settings);
      SPI.transfer(0x20);
      SPI.transfer(7);
      SPI.transfer(8);
      release(SENSOR);
      report("ilk", readRegister(0x20));
      report("ikinci", readRegister(0x21));
      break;
    case 'x':  // yazınca sıfırlayan, okununca silinen yazmaçlar
      select(SENSOR, settings);
      SPI.transfer16(0x3001);
      release(SENSOR);
      report("sifir", readRegister(0x20));
      report("bayrak", readRegister(0x31));
      report("bayrak", readRegister(0x31));
      break;
    case 'u':  // çipte olmayan yazmaç
      report("bos", readRegister(0x77));
      report("bos", readRegister(0x77));
      break;
    case 's': {  // her baytı 4 ms süren hatta, ölçüm okunurken yenilenir
      select(SENSOR, SPISettings(2000, MSBFIRST, SPI_MODE0));
      SPI.transfer(READ | 0x10);
      const byte high = SPI.transfer(0);
      const byte low = SPI.transfer(0);
      release(SENSOR);
      report("fark", high - low);
      report("yeni", readRegister(0x10) != high);
      break;
    }
    case 'e': {
      select(DELAY, mode1);
      byte data[] = {5, 6, 7};
      SPI.transfer(data, 3);
      release(DELAY);
      report("ikinci", data[1]);
      report("ucuncu", data[2]);
      select(DELAY, mode1);
      report("uzunluk", SPI.transfer(0));
      release(DELAY);
      break;
    }
    case '6':
      select(DELAY, mode1);
      SPI.transfer(0x12);
      report("onalti", SPI.transfer16(0x3456));  // önce 0x12, sonra 0x34 döner
      release(DELAY);
      break;
    case 'l':  // yanlış bit sırası: 0xF1, çipe 0x8F (0x0F'i oku) olarak gider
      select(SENSOR, SPISettings(1000000, LSBFIRST, SPI_MODE0));
      SPI.transfer(0xF1);
      report("ters", SPI.transfer(0));
      release(SENSOR);
      break;
    case 'm':
      select(DELAY, settings);
      report("mod", SPI.transfer(1));
      report("mod", SPI.transfer(1));
      release(DELAY);
      break;
    case 'n':
      report("bos", SPI.transfer(1));
      report("bos", SPI.transfer(1));
      break;
    case 'b':
      select(SENSOR, settings);
      select(DELAY, settings);
      SPI.transfer(0);
      release(SENSOR);
      release(DELAY);
      break;
    case 't': {  // 1 MHz'de 100 bayt
      byte data[100];
      select(SENSOR, settings);
      const unsigned long start = micros();
      SPI.transfer(data, 100);
      const unsigned long elapsed = micros() - start;
      release(SENSOR);
      report("sure", elapsed);
      break;
    }
    case '!':
      select(DELAY, mode1);
      SPI.transfer('!');
      release(DELAY);
      break;
  }
}

void select(int cs, SPISettings with) {
  SPI.beginTransaction(with);
  digitalWrite(cs, LOW);
}

void release(int cs) {
  digitalWrite(cs, HIGH);
  SPI.endTransaction();
}

int readRegister(int number) {
  select(SENSOR, settings);
  SPI.transfer(READ | number);
  const int value = SPI.transfer(0);
  release(SENSOR);
  return value;
}

void report(const char* name, long value) {
  Serial.print(name);
  Serial.print(' ');
  Serial.println(value);
}
