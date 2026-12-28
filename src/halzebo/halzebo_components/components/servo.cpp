/// Hobi servosu; kod onu Servo.h ile sürer:
///
///     <component type="HalzeboServo">
///       <pin>6</pin>
///       <joint>arm_joint</joint>
///       <min>-1.57</min>                     <!-- rad: servo.write(0)'daki açı -->
///       <max>1.57</max>                      <!-- servo.write(180)'deki açı -->
///       <stall_torque>0.18</stall_torque>    <!-- Nm, dururken (SG90: 1,8 kg·cm) -->
///       <no_load_speed>10.0</no_load_speed>  <!-- rad/s, yüksüz (SG90: 0,1 s / 60 derece) -->
///     </component>
///
/// Darbe kesilince (servo.detach()) motor boşta kalır.

#include <algorithm>
#include <cstdint>
#include <stdexcept>

#include <gz/sim/Joint.hh>

#include "halzebo/component.hpp"

namespace {

// Servo.h'nin 0 ve 180 derece için yolladığı darbeler
constexpr double kMinPulseUs = 544.0;
constexpr double kMaxPulseUs = 2400.0;
// Bunların dışındaki darbeyi servo tanımaz
constexpr double kShortestUs = 400.0;
constexpr double kLongestUs = 2600.0;
constexpr std::uint64_t kLostUs = 100000;  // Bu kadar darbesiz kalan servo boşta sayılır
// Servonun içindeki denetim: hedefe bu kadar kala gerilimi kısar, hıza göre önceden frenler
constexpr double kFullVoltageError = 0.1;  // rad
constexpr double kLookAhead = 0.02;        // s

class HalzeboServo : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        pin_.connect(halzebo::required<int>(sdf, "pin"));
        min_ = halzebo::required<double>(sdf, "min");
        max_ = halzebo::required<double>(sdf, "max");
        if (!(min_ < max_)) {
            throw std::runtime_error("<min>, <max>'tan küçük olmalı");
        }
        stall_torque_ = halzebo::required_positive(sdf, "stall_torque");
        no_load_speed_ = halzebo::required_positive(sdf, "no_load_speed");
        joint_ = halzebo::required_joint(sdf, model, ecm);
        joint_.EnablePositionCheck(ecm);
        joint_.EnableVelocityCheck(ecm);
        pin_.on_change([this](const halzebo::board::Change& change) {
            if (change.level()) {
                rose_us_ = change.time_us;
                return;
            }
            const double pulse = static_cast<double>(change.time_us - rose_us_);
            if (pulse < kShortestUs || pulse > kLongestUs) {
                return;
            }
            const double ratio = (pulse - kMinPulseUs) / (kMaxPulseUs - kMinPulseUs);
            target_ = min_ + std::clamp(ratio, 0.0, 1.0) * (max_ - min_);
            lost_at_us_ = change.time_us + kLostUs;
        });
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto position = joint_.Position(ecm);
        const auto velocity = joint_.Velocity(ecm);
        if (halzebo::board::time_us() >= lost_at_us_ || !position || position->empty() ||
            !velocity || velocity->empty()) {
            return;  // Darbe yok ya da Gazebo eklemi henüz hesaplamadı
        }
        const double speed = (*velocity)[0];
        const double error = target_ - (*position)[0] - kLookAhead * speed;
        const double voltage = std::clamp(error / kFullVoltageError, -1.0, 1.0);
        const double torque = stall_torque_ * (voltage - speed / no_load_speed_);
        joint_.SetForce(ecm, {std::clamp(torque, -stall_torque_, stall_torque_)});
    }

private:
    halzebo::board::Pin pin_;
    double min_ = 0.0;
    double max_ = 0.0;
    double stall_torque_ = 0.0;
    double no_load_speed_ = 0.0;
    gz::sim::Joint joint_;
    std::uint64_t rose_us_ = 0;
    std::uint64_t lost_at_us_ = 0;  ///< İlk darbeye dek 0: servo boşta
    double target_ = 0.0;
};
HALZEBO_COMPONENT(HalzeboServo)

}  // namespace
