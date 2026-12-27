/// @file imu.h
/// @brief Kartın I2C hattındaki MPU6050. Ölçüm hamdır: jiroskobun sıfır kaymasını bilgisayar
///        öğrenir (tamr_base/odometry).

#pragma once

/// Eksenler: x ileri, y sol, z yukarı.
struct ImuSample {
    float angular_velocity[3];  ///< rad/s
    float acceleration[3];      ///< m/s², yerçekimi dahil: düz dururken z yaklaşık +9.8
};

/// Çipi uyandırıp ayarlar. Çip yanıt vermezse false; sonra yeniden çağrılabilir.
bool imuBegin();

/// Son ölçümü okur, 400 kHz'de 0.4 ms sürer. Okunamazsa `sample` değişmez, false döner.
bool imuRead(ImuSample& sample);
