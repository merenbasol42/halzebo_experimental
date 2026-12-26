/// @file odometry.hpp
/// @brief Diferansiyel sürüşlü robotun odometrisi: tekerlek açıları ve (varsa) jiroskop.

#pragma once

#include <cmath>
#include <optional>

namespace tamr_base {

class Odometry {
public:
    Odometry(double wheel_radius, double wheel_separation)
        : radius_(wheel_radius), separation_(wheel_separation) {}

    /// Tekerleklerin toplam açısı (rad), ölçüm anı (s) ve z eksenindeki jiroskop (rad/s).
    /// İlk çağrı yalnızca başlangıcı belirler.
    ///
    /// Yol tekerleklerden gelir. Dönüş, jiroskop varsa ondan: tekerlek kayınca ya da
    /// tekerlek aralığı tam bilinmeyince dönüş hatası yol hatasından çok daha hızlı büyür.
    void update(double left, double right, double time, std::optional<double> gyro)
    {
        const double dt = time - time_;
        const double left_turned = left - left_;
        const double right_turned = right - right_;
        left_ = left;
        right_ = right;
        time_ = time;
        if (!started_ || dt <= 0.0) {
            started_ = true;
            last_rate_ = gyro.value_or(0.0) - bias_;
            linear_ = angular_ = 0.0;
            return;
        }

        const double distance = radius_ * (left_turned + right_turned) / 2.0;
        double turn = radius_ * (right_turned - left_turned) / separation_;
        if (gyro) {
            const bool standing =
                std::fabs(left_turned) < kStandingAngle && std::fabs(right_turned) < kStandingAngle;
            if (standing) {
                // Dururken ölçülen hız jiroskobun sıfır kaymasıdır; dönüş sayılmaz
                bias_ += kBiasFilter * (*gyro - bias_);
                turn = 0.0;
            } else {
                turn = (last_rate_ + *gyro - bias_) / 2.0 * dt;
            }
            last_rate_ = *gyro - bias_;
        }

        x_ += distance * std::cos(yaw_ + turn / 2.0);
        y_ += distance * std::sin(yaw_ + turn / 2.0);
        yaw_ = std::remainder(yaw_ + turn, 2.0 * M_PI);
        linear_ = distance / dt;
        angular_ = turn / dt;
    }

    double x() const { return x_; }
    double y() const { return y_; }
    double yaw() const { return yaw_; }          ///< rad, -pi..pi
    double linear() const { return linear_; }    ///< m/s
    double angular() const { return angular_; }  ///< rad/s

private:
    static constexpr double kStandingAngle = 2e-4;  // rad; 50 Hz'de 0.7 mm/s
    static constexpr double kBiasFilter = 0.01;     // 50 Hz'de 2 saniyelik zaman sabiti

    double radius_;
    double separation_;
    bool started_ = false;
    double left_ = 0.0, right_ = 0.0, time_ = 0.0;
    double last_rate_ = 0.0, bias_ = 0.0;
    double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
    double linear_ = 0.0, angular_ = 0.0;
};

}  // namespace tamr_base
