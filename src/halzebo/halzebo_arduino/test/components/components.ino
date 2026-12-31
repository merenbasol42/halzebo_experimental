// test_components.cc'nin sketch'i. Seri porttan gelen tek harflik komutla bir denemeyi başlatır.
const int STEP_PIN = 4;
const int PWM_PIN = 5;
const int ENCODER_A = 20;
const int ENCODER_B = 21;
const int SWITCH_PIN = 22;

volatile long ticks = 0;
volatile int rises = 0;

void setup() {
  Serial.begin(115200);
  report("ilk", digitalRead(SWITCH_PIN));
  report("ilk", analogRead(A0));
  attachInterrupt(digitalPinToInterrupt(A0), onAnalogRise, RISING);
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
    case 'o':
      report("analog", analogRead(A0));
      analogReadResolution(12);
      report("12 bit", analogRead(A0));
      analogReadResolution(10);
      report("seviye", digitalRead(A0));
      report("yukselis", rises);
      break;
    case 'O':  // kodun ya da anahtarın sürdüğü pin ya 0 ya tam okunur
      analogWrite(PWM_PIN, 102);
      report("pwm", analogRead(PWM_PIN));
      digitalWrite(PWM_PIN, HIGH);
      report("yuksek", analogRead(PWM_PIN));
      report("anahtar", analogRead(SWITCH_PIN));
      report("bos", analogRead(A5));
      break;
    case 's': {
      const unsigned long start = micros();
      for (int i = 0; i < 50; ++i) {
        analogRead(A0);
      }
      report("sure", micros() - start);
      break;
    }
    case 'w':  // komponentin sürdüğü pine kod yazamaz
      digitalWrite(SWITCH_PIN, LOW);
      analogWrite(SWITCH_PIN, 0);
      analogWrite(SWITCH_PIN, 0);
      report("anahtar", digitalRead(SWITCH_PIN));
      break;
    case 'u':  // iç direnç yoktur: yalnızca komponentin sürmediği pinde fark eder
      pinMode(SWITCH_PIN, INPUT_PULLUP);
      pinMode(STEP_PIN, INPUT);
      pinMode(PWM_PIN, INPUT_PULLUP);
      pinMode(PWM_PIN, INPUT_PULLUP);
      report("okunan", digitalRead(PWM_PIN));
      break;
    case 'l':  // seviye kesmesi yoktur
      attachInterrupt(digitalPinToInterrupt(SWITCH_PIN), onA, LOW);
      attachInterrupt(digitalPinToInterrupt(SWITCH_PIN), onA, LOW);
      attachInterrupt(digitalPinToInterrupt(ENCODER_A), onA, FALLING);
      break;
  }
}

void report(const char* name, long value) {
  Serial.print(name);
  Serial.print(' ');
  Serial.println(value);
}

void onAnalogRise() { rises = rises + 1; }
void onA() { ticks = ticks + (digitalRead(ENCODER_A) != digitalRead(ENCODER_B) ? 1 : -1); }
void onB() { ticks = ticks + (digitalRead(ENCODER_A) == digitalRead(ENCODER_B) ? 1 : -1); }
