// L298N ile sürülen kolu 1 ile -1 radyan arasında götürüp getirir, hedefteyken LED'i yakar.
// Gazebo'da da gerçek kartta da bu dosya, değişmeden derlenir.

// Kartın pinleri. Simülasyonda sürücü gazebo/arm.sdf'te, enkoder ve LED gazebo/halzebo.yaml'da takılır
const int ENA = 7;
const int IN1 = 5;  // IN1 ve IN2'ye PWM verilir; Uno'da PWM 3, 5, 6, 9, 10 ve 11'dedir
const int IN2 = 6;
const int LED = 13;
const int ENCODER_A = 2;  // Uno'da kesme yalnızca 2 ve 3'te vardır
const int ENCODER_B = 3;

const float RADIANS_PER_TICK = 2 * PI / 4000;
const float GAIN = 1.0;  // radyan başına PWM doluluğu

volatile long ticks = 0;

void setup() {
  Serial.begin(115200);
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(LED, OUTPUT);
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), onEncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), onEncoderB, CHANGE);
  digitalWrite(ENA, HIGH);
}

void loop() {
  moveTo(1.0);
  delay(1000);
  moveTo(-1.0);
  delay(1000);
}

// 2 saniye boyunca hedefe sürer, sonra frenler
void moveTo(float target) {
  const unsigned long start = millis();
  while (millis() - start < 2000) {
    const float error = target - armAngle();
    drive(GAIN * error);
    digitalWrite(LED, fabs(error) < 0.02 ? HIGH : LOW);
  }
  drive(0);

  Serial.print("hedef ");
  Serial.print(target);
  Serial.print("  aci ");
  Serial.println(armAngle());
}

// duty: -1 (tam geri) .. 1 (tam ileri). PWM, ENA'ya değil IN uçlarına verilir: aradaki boşluklarda
// L298N motoru frenler ve kol hedefte durur. ENA'ya verilseydi boşluklarda motor serbest kalırdı.
void drive(float duty) {
  const int pwm = constrain(fabs(duty), 0, 1) * 255;
  analogWrite(IN1, duty > 0 ? pwm : 0);
  analogWrite(IN2, duty > 0 ? 0 : pwm);
}

float armAngle() {
  noInterrupts();  // Uno sayıyı tek seferde okuyamaz, arada kesme gelmesin
  const long count = ticks;
  interrupts();
  return count * RADIANS_PER_TICK;
}

void onEncoderA() { ticks = ticks + (digitalRead(ENCODER_A) != digitalRead(ENCODER_B) ? 1 : -1); }
void onEncoderB() { ticks = ticks + (digitalRead(ENCODER_A) == digitalRead(ENCODER_B) ? 1 : -1); }
