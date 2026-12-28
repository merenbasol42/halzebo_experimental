/// @file imu.hpp
/// @brief IMU ölçümü. Gerçek ve simüle sensörler aynı yapıyı, aynı birimlerle döndürür.

#pragma once

namespace halzebo {

struct Vector3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

/// Eksenler sensörün takılı olduğu gövdeninkidir.
struct ImuSample {
    Vector3 angular_velocity;  ///< rad/s
    Vector3 acceleration;      ///< m/s², yerçekimi dahil: düz dururken z yaklaşık +9.8
};

}  // namespace halzebo
