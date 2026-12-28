// test_components.cc'nin sketch'i. Seri porttan gelen her harf bir iştir.
#include <MPU6050_light.h>
#include <SPI.h>
#include <Servo.h>
#include <Wire.h>

const int PWM = 9;
const int DIR = 8;
const int ENCODER_A = 2;
const int ENCODER_B = 3;
const int ABOVE = 4;
const int BELOW = 6;
const int BUTTON = 5;
const int LED = 13;
const int TRIG = 10;
const int ECHO = 11;
const int SERVO = 12;
const int ENA = 7;
const int IN1 = 15;
const int IN2 = 16;
const int ADC_CS = 17;
const int AS5600 = 0x36;

Servo servo;
MPU6050 mpu(Wire);

volatile long ticks = 0;
volatile int firstEdge = 0;  // Enkoderin ilk değişen ucu
volatile int edges = 0;      // ABOVE anahtarının değişimleri

void setup() {
  Serial.begin(115200);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), onA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), onB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ABOVE), onSwitch, CHANGE);
}

void loop() {
  while (Serial.available() == 0) {
  }
  switch (Serial.read()) {
    case 'f': drive(HIGH, 255); break;
    case 'r': drive(LOW, 255); break;
    case 'h': drive(HIGH, 128); break;
    case '0': drive(HIGH, 0); break;
    case 'L': digitalWrite(LED, HIGH); break;
    case 'l': digitalWrite(LED, LOW); break;
    case 't':
      report(firstEdge);
      report(ticks);
      break;
    case 's':
      report(digitalRead(ABOVE));
      report(digitalRead(BELOW));
      report(edges);
      break;
    case 'a': report(analogRead(A0)); break;
    case 'b': report(digitalRead(BUTTON)); break;
    case 'u':
      digitalWrite(TRIG, HIGH);
      delayMicroseconds(10);
      digitalWrite(TRIG, LOW);
      report(pulseIn(ECHO, HIGH));
      break;
    case 'q':
      servo.attach(SERVO);
      servo.write(180);
      break;
    case 'w': servo.write(0); break;
    case 'x': servo.detach(); break;
    case 'd': bridge(HIGH, 128, 0); break;    // L298N: yarım gerilim
    case 'e': bridge(LOW, 128, 0); break;     // serbest
    case 'k': bridge(HIGH, 255, 255); break;  // fren
    case 'm':
      SPI.begin();
      pinMode(ADC_CS, OUTPUT);
      report(readAdc(0));
      report(readAdc(1));
      break;
    case 'g':
      Wire.begin();
      report(mpu.begin());
      mpu.calcOffsets(true, false);  // dururken jiroskobun sıfırını ölçer, yarım saniyeden uzun sürer
      break;
    case 'i':
      mpu.update();
      report(lround(mpu.getGyroZ() * 10));
      report(lround(mpu.getAccZ() * 100));
      break;
    case 'c':
      Wire.begin();
      report(readAs5600(0x0C, 2));
      report(readAs5600(0x0E, 2));
      report(readAs5600(0x0B, 1) >> 5 & 1);  // mıknatıs var mı?
      break;
  }
}

void drive(int direction, int pwm) {
  digitalWrite(DIR, direction);
  analogWrite(PWM, pwm);
}

void bridge(int enable, int in1, int in2) {
  digitalWrite(ENA, enable);
  analogWrite(IN1, in1);
  analogWrite(IN2, in2);
}

// MCP3008'in bir kanalı, 0..1023
int readAdc(int channel) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(ADC_CS, LOW);
  SPI.transfer(0x01);
  const byte high = SPI.transfer(0x80 | channel << 4) & 0x03;
  const byte low = SPI.transfer(0);
  digitalWrite(ADC_CS, HIGH);
  SPI.endTransaction();
  return high << 8 | low;
}

int readAs5600(int number, int size) {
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

void report(long value) {
  Serial.print(value);
  Serial.print(' ');
}

void onA() {
  if (firstEdge == 0) firstEdge = ENCODER_A;
  ticks = ticks + (digitalRead(ENCODER_A) != digitalRead(ENCODER_B) ? 1 : -1);
}

void onB() {
  if (firstEdge == 0) firstEdge = ENCODER_B;
  ticks = ticks + (digitalRead(ENCODER_A) == digitalRead(ENCODER_B) ? 1 : -1);
}

void onSwitch() { edges = edges + 1; }
