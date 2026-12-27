// tamr'ın kart kodu: bilgisayarın seri porttan verdiği hızla iki tekeri sürer, enkoder ve IMU
// ölçümlerini yollar. Gazebo'da da gerçek kartta da bu klasör derlenir.
//
//   drive.cpp    sürüş denetleyicisi; donanıma dokunmaz
//   encoder.cpp  tekerlek enkoderlerinin sayacı
//   imu.cpp      MPU6050
//   robot.h      pinler, ölçüler, sınırlar
//
// Seri portun protokolü: tamr_protocol/protocol.h
#ifdef ARDUINO_ARCH_ESP32
#include <esp_task_wdt.h>
#endif
#include <tamr_protocol/protocol.h>

#include "drive.h"
#include "encoder.h"
#include "imu.h"
#include "robot.h"

const uint32_t STEP_US = 10000;
const int STATE_STEPS = 2;    // 50 Hz
const int STATUS_STEPS = 20;  // 5 Hz

Drive drive;
frame_parser_t parser = {};
ImuSample imu = {};
bool imuWorks = false;
uint32_t lastStep = 0;  // us
int steps = 0;

void setup() {
  encoderBegin(LEFT, ENCODER_A_PINS[LEFT], ENCODER_B_PINS[LEFT]);
  encoderBegin(RIGHT, ENCODER_A_PINS[RIGHT], ENCODER_B_PINS[RIGHT]);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  for (int wheel = LEFT; wheel <= RIGHT; ++wheel) {
    pinMode(DIR_PINS[wheel], OUTPUT);
    pinMode(PWM_PINS[wheel], OUTPUT);
#ifdef ARDUINO_ARCH_ESP32
    analogWriteFrequency(PWM_PINS[wheel], 20000);  // insan kulağının üstünde
#endif
    setMotor(wheel, 0);
  }
#ifdef ARDUINO_ARCH_ESP32
  // loop() bir saniye takılırsa kart yeniden başlar: PWM donanımı son değerini sürdürürdü,
  // takılan kod motoru döndürmeye devam etmemeli
  esp_task_wdt_config_t watchdog = {};
  watchdog.timeout_ms = 1000;
  watchdog.idle_core_mask = 1 << 0;
  watchdog.trigger_panic = true;
  esp_task_wdt_reconfigure(&watchdog);
  enableLoopWDT();
#endif
  Serial.begin(115200);
  imuWorks = imuBegin();
  lastStep = micros();
  drive.begin(lastStep, encoderTicks(LEFT), encoderTicks(RIGHT));
}

void loop() {
  receiveCommands();
  const uint32_t now = micros();
  const uint32_t elapsed = now - lastStep;
  if (elapsed < STEP_US) {
    return;
  }
  lastStep += elapsed - elapsed % STEP_US;  // geç kalınan adımlar atlanır, aralık kaymaz

  drive.update(now, encoderTicks(LEFT), encoderTicks(RIGHT), digitalRead(ESTOP_PIN) == HIGH);
  setMotor(LEFT, drive.wheel(LEFT).duty);
  setMotor(RIGHT, drive.wheel(RIGHT).duty);

  if (steps % STATUS_STEPS == 0) {
    if (!imuWorks) {
      imuWorks = imuBegin();  // sonradan takılan ya da yeniden başlayan çip
    }
    sendStatus();
  }
  if (steps % STATE_STEPS == 0) {
    imuWorks = imuWorks && imuRead(imu);
    if (!imuWorks) {
      imu = {};  // robot, son ölçülen hızla dönüyor görünmesin
    }
    sendState();
  }
  steps = (steps + 1) % STATUS_STEPS;
}

// duty: -1 (tam geri) .. 1 (tam ileri); 0'da motor frenler
void setMotor(int wheel, float duty) {
  digitalWrite(DIR_PINS[wheel], duty >= 0 ? HIGH : LOW);
  analogWrite(PWM_PINS[wheel], lroundf(fabsf(duty) * 255));
}

void receiveCommands() {
  while (Serial.available() > 0) {
    velocity_message_t message;
    if (frame_push(&parser, Serial.read()) &&
        frame_read(&parser, MESSAGE_VELOCITY, &message, sizeof(message))) {
      drive.command(micros(), message.linear, message.angular);
    }
  }
}

void sendState() {
  state_message_t message = {};
  message.time_us = drive.time_us();
  for (int wheel = LEFT; wheel <= RIGHT; ++wheel) {
    message.ticks[wheel] = drive.wheel(wheel).ticks;
    message.wheel_speed[wheel] = drive.wheel(wheel).speed;
  }
  for (int axis = 0; axis < 3; ++axis) {
    message.angular_velocity[axis] = imu.angular_velocity[axis];
    message.acceleration[axis] = imu.acceleration[axis];
  }
  send(MESSAGE_STATE, &message, sizeof(message));
}

void sendStatus() {
  status_message_t message = {};
  message.protocol_version = PROTOCOL_VERSION;
  message.flags = (drive.estop() ? STATUS_ESTOP : 0) |
                  (drive.command_timeout() ? STATUS_COMMAND_TIMEOUT : 0) |
                  (imuWorks ? 0 : STATUS_IMU_MISSING);
  message.bad_frames = parser.bad_frames;
  send(MESSAGE_STATUS, &message, sizeof(message));
}

// Bilgisayar okumuyorsa ileti atılır: dolu port motor denetimini bekletmemeli
void send(uint8_t type, const void* message, uint8_t size) {
  uint8_t frame[FRAME_MAX_SIZE];
  const size_t length = frame_encode(type, message, size, frame);
  if (Serial.availableForWrite() >= static_cast<int>(length)) {
    Serial.write(frame, length);
  }
}
