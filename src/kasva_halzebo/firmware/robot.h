/// @file robot.h
/// @brief Kasva'nın MCU'daki sabitleri. Birimler: metre, saniye, radyan.
///
/// Ölçüler kasva_description'daki URDF ile; kablolama, motor ve enkoder değerleri
/// config/halzebo.yaml ile aynı olmalıdır. Ayrışırlarsa test_kasva.py başarısız olur.

#ifndef KASVA_ROBOT_H
#define KASVA_ROBOT_H

// Tekerlekler; enkoder numaraları da bunlardır
#define LEFT 0
#define RIGHT 1

// Motor sürücülerinin bağlı olduğu PWM kanalları ve yön pinleri
#define LEFT_PWM_CHANNEL 0
#define LEFT_DIR_PIN 0
#define RIGHT_PWM_CHANNEL 1
#define RIGHT_DIR_PIN 1

// Ölçüler
#define WHEEL_RADIUS 0.08f
#define WHEEL_SEPARATION 0.494f
#define TICKS_PER_REV 40000.0f

// Sürüş sınırları; ivmeler kasva_description'daki DiffDrive ile aynı
#define MAX_WHEEL_SPEED 15.0f  // rad/s (1.2 m/s); üstünde motorun denetim payı kalmıyor
#define LINEAR_ACCELERATION 1.5f
#define LINEAR_DECELERATION 3.0f
#define ANGULAR_ACCELERATION 8.0f

// Tekerlek hızı denetleyicisi (çıkış: duty)
#define NO_LOAD_SPEED 20.0f  // rad/s
#define SPEED_KP 0.2f
#define SPEED_KI 1.0f
// rad/s² başına duty: robotun bir tekerleğe düşen ataleti (0.125 kg m²) / durma torku (12 Nm).
// Yüksüz robota göredir; olmayınca integral ivmelenirken birikip duruşu aştırıyor.
#define ACCELERATION_GAIN 0.0104f

#define ODOMETRY_PERIOD_US 20000u
// Bu süre komut gelmezse dur. Klavyede basılı tutulan tuş 0.5 s sonra yinelenmeye başlar;
// daha kısa olursa klavyeyle sürerken robot kalkışta takılır.
#define COMMAND_TIMEOUT_US 600000u

#endif  // KASVA_ROBOT_H
