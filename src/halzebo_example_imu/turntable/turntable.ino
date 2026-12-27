// Tablayı, enkoder olmadan, üstündeki MPU6050'nin jiroskobuyla sabit hızda döndürür: 3 saniye
// saniyede 90 derece, 3 saniye ters yöne. Gazebo'da da gerçek kartta da bu dosya derlenir.
#include <Wire.h>
#include <MPU6050_light.h>

// Kartın pinleri. Simülasyonda bunların neye bağlı olduğu gazebo/turntable.sdf'tedir.
// MPU6050 kartın I2C pinlerine takılır: Uno'da A4 ve A5, ESP32-S3'te 8 ve 9
const int MOTOR_PWM = 5;
const int MOTOR_DIR = 4;

const float SPEED = 90;         // derece/saniye
const float GAIN = 0.02;        // PWM doluluğundaki değişim: (derece/saniye) başına saniyede
const float MAX_DUTY = 0.6;

MPU6050 mpu(Wire);
float duty = 0;
unsigned long lastControl = 0;  // us
unsigned long lastPrint = 0;    // ms

void setup() {
  Serial.begin(115200);
  pinMode(MOTOR_PWM, OUTPUT);
  pinMode(MOTOR_DIR, OUTPUT);
  Wire.begin();
  Wire.setClock(400000);
  while (mpu.begin() != 0) {
    Serial.println("MPU6050 bulunamadi");
    delay(1000);
  }
  mpu.calcOffsets(true, false);  // tabla dururken jiroskobun sıfırını ölçer, yarım saniyeden uzun sürer
  lastControl = micros();
}

void loop() {
  mpu.update();
  const unsigned long now = micros();
  const float seconds = (now - lastControl) * 1e-6;
  lastControl = now;

  const float target = (millis() / 3000) % 2 == 0 ? SPEED : -SPEED;
  duty += GAIN * (target - mpu.getGyroZ()) * seconds;
  duty = constrain(duty, -MAX_DUTY, MAX_DUTY);
  digitalWrite(MOTOR_DIR, duty >= 0 ? HIGH : LOW);
  analogWrite(MOTOR_PWM, fabs(duty) * 255);

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print("hedef ");
    Serial.print(target);
    Serial.print("  olculen ");
    Serial.print(mpu.getGyroZ());
    Serial.print("  ivme z ");
    Serial.println(mpu.getAccZ());  // g; düz duran tablada 1
  }
}
