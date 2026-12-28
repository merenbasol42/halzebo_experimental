/// PWM ve yön pinli sürücü ile ucundaki DC motor:
///
///     <component type="HalzeboMotor">
///       <pwm>9</pwm>                         <!-- oranı, motora giden gerilimin pile oranıdır -->
///       <dir>8</dir>                         <!-- yüksekken eklem artı yönde döner -->
///       <joint>arm_joint</joint>
///       <stall_torque>2.0</stall_torque>     <!-- Nm, dururken, tam gerilimde -->
///       <no_load_speed>6.0</no_load_speed>   <!-- rad/s, yüksüz, tam gerilimde -->
///       <max_torque>1.5</max_torque>         <!-- Nm, sürücünün akım sınırı -->
///     </component>
///
/// Motorun değerleri redüktörün çıkışındadır.

#include <algorithm>

#include <gz/sim/Joint.hh>

#include "halzebo/component.hpp"

namespace {

class HalzeboMotor : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        pwm_.connect(halzebo::required<int>(sdf, "pwm"));
        dir_.connect(halzebo::required<int>(sdf, "dir"));
        stall_torque_ = halzebo::required_positive(sdf, "stall_torque");
        no_load_speed_ = halzebo::required_positive(sdf, "no_load_speed");
        max_torque_ = halzebo::required_positive(sdf, "max_torque");
        joint_ = halzebo::required_joint(sdf, model, ecm);
        joint_.EnableVelocityCheck(ecm);
    }

    // Motor hızlandıkça torku düşer (zıt EMK). PWM 0 iken sürücü motorun uçlarını kısa devre eder:
    // aynı terim bu kez motoru frenler.
    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto velocity = joint_.Velocity(ecm);  // İlk adımda henüz boştur
        const double speed = velocity && !velocity->empty() ? (*velocity)[0] : 0.0;
        const double voltage = dir_.level() ? pwm_.duty() : -pwm_.duty();  // -1..1
        const double torque = stall_torque_ * (voltage - speed / no_load_speed_);
        joint_.SetForce(ecm, {std::clamp(torque, -max_torque_, max_torque_)});
    }

private:
    halzebo::board::Pin pwm_, dir_;
    double stall_torque_ = 0.0;
    double no_load_speed_ = 0.0;
    double max_torque_ = 0.0;
    gz::sim::Joint joint_;
};
HALZEBO_COMPONENT(HalzeboMotor)

}  // namespace
