/// Simüle MPU6050: ölçümü Gazebo'dan alır, çipin yazmaçlarına çipin biçiminde yazar. Yalnızca
/// simülasyonda derlenir. Kendi aygıtınız için kopyalayın; yazmaçlar çipin veri sayfasındadır.

#include "halzebo/gazebo_imu.hpp"
#include "halzebo/i2c_device.hpp"

namespace {

class SimulatedMpu6050 : public halzebo::I2cRegisters {
public:
    explicit SimulatedMpu6050(const char* link) : imu_(link) { power_on(); }

    void update(gz::sim::EntityComponentManager& ecm, const gz::sim::Model& model) override
    {
        imu_.update(ecm, model);
        const auto [w, a] = imu_.read();
        // Uykudaki çip ölçmez. Sketch'in seçtiği aralık bir büyüyünce birim başına sayı yarılanır
        const bool asleep = get(0x6B) & 0x40;
        const double per_g = asleep ? 0 : 16384 >> (get(0x1C) >> 3 & 3);
        const double per_degree = asleep ? 0 : 131.0 / (1 << (get(0x1B) >> 3 & 3));
        const double accel = per_g / 9.80665;
        const double gyro = per_degree * 180 / GZ_PI;
        set_be16(0x3B, {a.x * accel, a.y * accel, a.z * accel});
        set_be16(0x41, (25 - 36.53) * 340);  // Sıcaklık: hep 25 derece
        set_be16(0x43, {w.x * gyro, w.y * gyro, w.z * gyro});
    }

private:
    void power_on()
    {
        set(0x19, {0, 0, 0, 0});  // Örnekleme hızı ve süzgeç (etkisiz), jiroskop ve ivme aralığı
        set(0x68, 0);             // Sinyal yolu sıfırlaması (etkisiz)
        set(0x6B, 0x40);          // Güç: çip uykuda açılır, sketch uyandırmalıdır
        set(0x75, 0x68);          // WHO_AM_I
    }

    void on_write(std::uint8_t number, std::uint8_t value) override
    {
        if (number == 0x6B && (value & 0x80)) {
            power_on();  // Sıfırlama biti
        } else {
            set(number, value);
        }
    }

    halzebo::GazeboImu imu_;
};

halzebo::I2cConnection<SimulatedMpu6050> mpu{0x68, "table"};

}  // namespace
