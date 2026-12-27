// test_components.cc'nin sketch'i. Seri porttan gelen her harf bir iştir.
#include <Servo.h>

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

Servo servo;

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
  }
}

void drive(int direction, int pwm) {
  digitalWrite(DIR, direction);
  analogWrite(PWM, pwm);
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
