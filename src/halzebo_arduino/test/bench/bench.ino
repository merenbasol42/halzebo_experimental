// test_core.cc'nin sketch'i. Seri porttan gelen tek harflik komutla bir denemeyi başlatır.
#include <Doubler.h>

const int MOTOR_PIN = 9;
const int LED_PIN = 13;
const int BUTTON_PIN = 7;
const int ENCODER_A = 2;
const int ENCODER_B = 3;

volatile long ticks = 0;
volatile unsigned long pressedAt = 0;

void setup() {
  Serial.begin(115200);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), onA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), onB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButton, RISING);
  report("hazir", doubled(21));
}

void loop() {
  while (Serial.available() == 0) {
  }
  runCommand(Serial.read());
}

void runCommand(int command) {
  const unsigned long start = millis();
  switch (command) {
    case 'd':  // delay ve bekleyen döngü
      digitalWrite(LED_PIN, HIGH);
      delay(20);
      digitalWrite(LED_PIN, LOW);
      while (millis() - start < 50) {
      }
      report("sure", millis() - start);
      break;
    case 'e':
      noInterrupts();
      report("tik", ticks);
      interrupts();
      break;
    case 'k':  // kesmeler kapalıyken olanlar sonra gelir
      noInterrupts();
      delay(5);
      report("kapali", ticks);
      interrupts();
      delay(2);
      report("acik", ticks);
      break;
    case 'z':  // sıfır yazmak, gerçek kartlarda olduğu gibi derlenir
      Serial.write(0);
      break;
    case 'b':
      report("buton", pressedAt);
      break;
    case 'p':
      analogWrite(MOTOR_PIN, 51);
      delay(2);
      digitalWrite(MOTOR_PIN, HIGH);
      delay(2);
      digitalWrite(MOTOR_PIN, LOW);
      analogWrite(LED_PIN, 200);  // PWM'i olmayan pin
      break;
    case 'm':
      report("mikro", micros() < micros());
      break;
    case 's': {  // 9600'de 100 baytın ilk 64'ü tampona sığar, kalanı 37 ms bekletir
      Serial.begin(9600);
      for (int i = 0; i < 100; ++i) {
        Serial.write('.');
      }
      const unsigned long elapsed = millis() - start;
      Serial.begin(115200);
      report("yazma", elapsed);
      break;
    }
  }
}

void report(const char* name, long value) {
  Serial.print(name);
  Serial.print(' ');
  Serial.println(value);
}
