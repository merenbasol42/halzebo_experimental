/// Simüle MPU6050: ölçümü Gazebo'dan alır, çipin yazmaçlarına çipin biçiminde yazar. Kendi
/// I2C çipiniz için kopyalayıp sınıfın adını değiştirin; yazmaçlar çipin veri sayfasındadır.
///
///     <component type="HalzeboMpu6050">
///       <address>0x68</address>   <!-- AD0 ucu yüksekse 0x69 -->
///       <link>table</link>        <!-- çipin takılı olduğu gövde -->
///     </component>

#include <optional>
#include <string>

#include "halzebo/component.hpp"
#include "halzebo/gazebo_imu.hpp"
#include "halzebo/i2c.hpp"

namespace {

class HalzeboMpu6050 : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        registers_.connect(halzebo::required<int>(sdf, "address"));
        registers_.on_write([this](std::uint8_t number, std::uint8_t value) {
            if (number == 0x6B && (value & 0x80)) {
                power_on();  // Sıfırlama biti
            }
        });
        power_on();
        model_ = model;
        imu_.emplace(halzebo::required<std::string>(sdf, "link"));
        imu_->update(ecm, model_);  // Gövde yoksa hata şimdi çıksın
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        imu_->update(ecm, model_);
        const auto [w, a] = imu_->read();
        // Uykudaki çip ölçmez. Kodun seçtiği aralık bir büyüyünce birim başına sayı yarılanır
        const bool asleep = registers_.get(0x6B) & 0x40;
        const double per_g = asleep ? 0 : 16384 >> (registers_.get(0x1C) >> 3 & 3);
        const double per_degree = asleep ? 0 : 131.0 / (1 << (registers_.get(0x1B) >> 3 & 3));
        const double accel = per_g / 9.80665;
        const double gyro = per_degree * 180 / GZ_PI;
        registers_.set_be16(0x3B, {a.x * accel, a.y * accel, a.z * accel});
        registers_.set_be16(0x41, (25 - 36.53) * 340);  // Sıcaklık: hep 25 derece
        registers_.set_be16(0x43, {w.x * gyro, w.y * gyro, w.z * gyro});
    }

private:
    void power_on()
    {
        registers_.set(0x19, {0, 0, 0, 0});  // Örnekleme hızı ve süzgeç (etkisiz), jiroskop ve ivme aralığı
        registers_.set(0x68, 0);             // Sinyal yolu sıfırlaması (etkisiz)
        registers_.set(0x6B, 0x40);          // Güç: çip uykuda açılır, kod uyandırmalıdır
        registers_.set(0x75, 0x68);          // WHO_AM_I
    }

    halzebo::board::I2cRegisters registers_;
    gz::sim::Model model_;
    std::optional<halzebo::GazeboImu> imu_;
};
HALZEBO_COMPONENT(HalzeboMpu6050)

}  // namespace
