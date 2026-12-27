/// @file robot.h
/// @brief tamr'ın kartındaki sabitler. Birimler: metre, saniye, radyan.
///
/// Ölçüler tamr_description/urdf/base.xacro ve tamr_base/config/base.yaml ile; pinler, motor ve
/// enkoder değerleri tamr_description/urdf/gazebo.xacro ile aynı olmalıdır. Ayrışırlarsa
/// tamr_gazebo/test/test_simulation.py başarısız olur.

#pragma once

#include <stdint.h>

// Tekerlekler; aşağıdaki dizilerin sırası da budur
constexpr int LEFT = 0;
constexpr int RIGHT = 1;

// Kartın pinleri, ESP32-S3'e göre. MPU6050, kartın I2C pinlerindedir: SDA 8, SCL 9.
// N16R8'de kullanılamayanlar: 26-37 (flash ve PSRAM), 19-20 (USB), 43-44 (UART0); 0, 3, 45 ve 46
// açılış kipini seçer
constexpr uint8_t PWM_PINS[] = {4, 5};
constexpr uint8_t DIR_PINS[] = {6, 7};  // yüksek: ileri
constexpr uint8_t ENCODER_A_PINS[] = {15, 17};
constexpr uint8_t ENCODER_B_PINS[] = {16, 18};
// Acil durdurma butonu normalde kapalıdır ve pini toprağa çeker; basınca ya da kablo kopunca pin
// yükselir
constexpr uint8_t ESTOP_PIN = 10;

// Ölçüler
constexpr float WHEEL_RADIUS = 0.07f;
constexpr float WHEEL_SEPARATION = 0.32f;
constexpr float TICKS_PER_REV = 40000.0f;

// Sürüş sınırları
constexpr float MAX_WHEEL_SPEED = 15.0f;  // rad/s (1.05 m/s); üstünde motorun denetim payı kalmıyor
constexpr float LINEAR_ACCELERATION = 1.5f;
constexpr float LINEAR_DECELERATION = 3.0f;
constexpr float ANGULAR_ACCELERATION = 8.0f;

// Tekerlek hızı denetleyicisi (çıkış: duty)
constexpr float NO_LOAD_SPEED = 20.0f;  // rad/s
constexpr float SPEED_KP = 0.2f;
constexpr float SPEED_KI = 1.0f;
// rad/s² başına duty: robotun bir tekerleğe düşen ataleti (0.019 kg m²) / durma torku (2 Nm).
// Olmayınca integral ivmelenirken birikip duruşu aştırıyor.
constexpr float ACCELERATION_GAIN = 0.0093f;

// Bu süre komut gelmezse dur. Klavyede basılı tutulan tuş 0.5 s sonra yinelenmeye başlar;
// daha kısa olursa klavyeyle sürerken robot kalkışta takılır.
constexpr uint32_t COMMAND_TIMEOUT_US = 600000;
