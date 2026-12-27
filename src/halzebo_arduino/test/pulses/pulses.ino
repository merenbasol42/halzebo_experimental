// test_pulses.cc'nin sketch'i. Seri porttan gelen tek harflik komutla bir denemeyi başlatır.
#include <Servo.h>
#include <util/delay.h>

const int OUT = 4;     // Recorder izler
const int OTHER = 5;
const int TRIG = 6;    // Echo komponenti
const int ECHO = 7;
const int DATA_OUT = 8;  // ShiftRegister komponenti
const int DATA_IN = 9;
const int CLOCK = 10;

Servo servo;
volatile unsigned long riseUs = 0;
volatile unsigned long widthUs = 0;

void setup() { Serial.begin(115200); }

void loop() {
  while (Serial.available() == 0) {
  }
  runCommand(Serial.read());
}

void runCommand(int command) {
  const unsigned long start = micros();
  switch (command) {
    case 'p':
      trigger();
      report("darbe", pulseIn(ECHO, HIGH));
      break;
    case 'l':  // pinin alçak kaldığı süre: iki yankının arası
      trigger();
      trigger();
      report("ara", pulseInLong(ECHO, LOW));
      break;
    case 'y':  // darbe gelmez
      report("yok", pulseIn(ECHO, HIGH, 5000));
      report("sure", micros() - start);
      break;
    case 'u':  // darbe, süre bitmeden bitmez
      trigger();
      report("yarim", pulseIn(ECHO, HIGH, 600));
      break;
    case 'i':  // kod beklerken kesme yankıyı ölçer
      attachInterrupt(digitalPinToInterrupt(ECHO), onEcho, CHANGE);
      trigger();
      delay(5);
      report("kesme", widthUs);
      break;
    case 's':
      shiftOut(DATA_OUT, CLOCK, MSBFIRST, 0xB1);
      report("msb", shiftIn(DATA_IN, CLOCK, MSBFIRST));
      shiftOut(DATA_OUT, CLOCK, MSBFIRST, 0xB1);
      report("lsb", shiftIn(DATA_IN, CLOCK, LSBFIRST));
      shiftOut(DATA_OUT, CLOCK, LSBFIRST, 0xB1);
      report("ters", shiftIn(DATA_IN, CLOCK, MSBFIRST));
      break;
    case 't':  // 5 ms sürer, sonra kendi susar
      tone(OUT, 1000, 5);
      tone(OTHER, 1000);  // bir seferde tek ses
      delay(20);
      break;
    case 'n':
      tone(OUT, 440);
      delay(95);
      noTone(OUT);
      delay(20);
      tone(OTHER, 1000, 3);
      delay(20);
      break;
    case 'v':
      servo.attach(OUT);
      report("ilk", servo.readMicroseconds());
      servo.write(0);
      delay(50);
      servo.write(90);
      report("aci", servo.read());
      delay(40);
      servo.write(1000);
      report("mikro", servo.readMicroseconds());
      servo.write(270);
      report("en cok", servo.read());
      delay(30);
      servo.detach();
      report("takili", servo.attached());
      delay(50);
      break;
    case 'd':
      _delay_ms(1.5);
      _delay_us(500);
      report("sure", micros() - start);
      break;
    case 'w':  // komponentin sürdüğü pin
      tone(ECHO, 100);
      servo.attach(ECHO);
      report("bos", pulseIn(ECHO, HIGH, 1000));
      break;
  }
}

void trigger() {
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
}

void onEcho() {
  if (digitalRead(ECHO)) {
    riseUs = micros();
  } else {
    widthUs = micros() - riseUs;
  }
}

void report(const char* name, long value) {
  Serial.print(name);
  Serial.print(' ');
  Serial.println(value);
}
