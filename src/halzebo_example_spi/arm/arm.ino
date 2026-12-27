// Kolu 1 ile -1 radyan arasında götürüp getirir. Kolun açısını enkoderden değil, miline bağlı
// potansiyometreden bilir; onu SPI'daki MCP3008 çeviricisiyle okur.
// Gazebo'da da gerçek kartta da bu dosya, değişmeden derlenir.
#include <SPI.h>

// Kartın pinleri. Simülasyonda bunların neye bağlı olduğu gazebo/arm.sdf'tedir.
// MCP3008'in öbür uçları kartın SPI pinlerine takılır: DIN 11'e; DOUT Uno'da 12, ESP32-S3'te 13;
// CLK Uno'da 13, ESP32-S3'te 12. Kart 3.3 V ise MCP3008'i ve potansiyometreyi 3.3 V'la besleyin.
const int MOTOR_PWM = 9;
const int MOTOR_DIR = 8;
const int ADC_CS = 10;

const int CHANNEL = 0;           // potansiyometrenin takılı olduğu MCP3008 ucu
const float POT_RANGE = 4.72;    // radyan: 0 ile 1023 arasında dönen açı, 270 derece
const float GAIN = 1.0;          // radyan başına PWM doluluğu

const SPISettings ADC_SPI(1000000, MSBFIRST, SPI_MODE0);

void setup() {
  Serial.begin(115200);
  pinMode(MOTOR_PWM, OUTPUT);
  pinMode(MOTOR_DIR, OUTPUT);
  pinMode(ADC_CS, OUTPUT);
  digitalWrite(ADC_CS, HIGH);
  SPI.begin();
}

void loop() {
  moveTo(1.0);
  moveTo(-1.0);
}

// 3 saniye boyunca hedefe sürer
void moveTo(float target) {
  const unsigned long start = millis();
  while (millis() - start < 3000) {
    drive(GAIN * (target - armAngle()));
  }
  Serial.print("hedef ");
  Serial.print(target);
  Serial.print("  aci ");
  Serial.println(armAngle());
}

// duty: -1 (tam geri) .. 1 (tam ileri)
void drive(float duty) {
  digitalWrite(MOTOR_DIR, duty >= 0 ? HIGH : LOW);
  analogWrite(MOTOR_PWM, constrain(fabs(duty), 0, 1) * 255);
}

// Potansiyometrenin ortası 0 radyandır
float armAngle() { return (readAdc(CHANNEL) / 1023.0 - 0.5) * POT_RANGE; }

// 0..1023
int readAdc(int channel) {
  SPI.beginTransaction(ADC_SPI);
  digitalWrite(ADC_CS, LOW);
  SPI.transfer(0x01);                                          // başla
  const byte high = SPI.transfer(0x80 | channel << 4) & 0x03;  // kanal; dönen: üst 2 bit
  const byte low = SPI.transfer(0);                            // alt 8 bit
  digitalWrite(ADC_CS, HIGH);
  SPI.endTransaction();
  return high << 8 | low;
}
