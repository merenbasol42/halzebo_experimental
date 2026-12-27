// test_components.cc'nin sketch'i. Seri porttan gelen tek harflik komutla bir denemeyi başlatır.
const int STEP_PIN = 4;
const int PWM_PIN = 5;
const int ENCODER_A = 20;
const int ENCODER_B = 21;
const int SWITCH_PIN = 22;

volatile long ticks = 0;

void setup() {
  Serial.begin(115200);
  report("ilk", digitalRead(SWITCH_PIN));
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), onA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), onB, CHANGE);
}

void loop() {
  while (Serial.available() == 0) {
  }
  runCommand(Serial.read());
}

void runCommand(int command) {
  switch (command) {
    case 'p':  // hepsi tek bir fizik adımına sığar
      for (int i = 0; i < 50; ++i) {
        digitalWrite(STEP_PIN, HIGH);
        delayMicroseconds(4);
        digitalWrite(STEP_PIN, LOW);
        delayMicroseconds(6);
      }
      break;
    case 'a':
      analogWrite(PWM_PIN, 51);
      analogWrite(PWM_PIN, 51);
      digitalWrite(PWM_PIN, HIGH);
      analogWrite(PWM_PIN, 300);
      report("okunan", digitalRead(PWM_PIN));
      analogWrite(PWM_PIN, 102);
      break;
    case 'e':
      report("tik", ticks);
      break;
    case 'k':  // kesmeler kapalıyken olanlar sonra gelir, pin ise o anki hâliyle okunur
      noInterrupts();
      delay(5);
      report("kapali", ticks);
      report("A", digitalRead(ENCODER_A));
      interrupts();
      delay(2);
      report("acik", ticks);
      break;
    case 'w':  // komponentin sürdüğü pine kod yazamaz
      digitalWrite(SWITCH_PIN, LOW);
      analogWrite(SWITCH_PIN, 0);
      analogWrite(SWITCH_PIN, 0);
      report("anahtar", digitalRead(SWITCH_PIN));
      break;
  }
}

void report(const char* name, long value) {
  Serial.print(name);
  Serial.print(' ');
  Serial.println(value);
}

void onA() { ticks = ticks + (digitalRead(ENCODER_A) != digitalRead(ENCODER_B) ? 1 : -1); }
void onB() { ticks = ticks + (digitalRead(ENCODER_A) == digitalRead(ENCODER_B) ? 1 : -1); }
