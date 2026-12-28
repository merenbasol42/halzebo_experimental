/// L298N sürücüsünün bir kanalı ve ucundaki DC motor. Pinle bağlanan kendi komponentiniz için
/// kopyalayıp sınıfın adını değiştirin:
///
///     <component type="HalzeboL298n">
///       <ena>7</ena>
///       <in1>5</in1>
///       <in2>6</in2>
///       <joint>arm_joint</joint>
///       <stall_torque>2.0</stall_torque>     <!-- Nm, dururken, tam gerilimde -->
///       <no_load_speed>6.0</no_load_speed>   <!-- rad/s, yüksüz, tam gerilimde -->
///     </component>

#include <gz/sim/Joint.hh>

#include "halzebo/component.hpp"

namespace {

class HalzeboL298n : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        ena_.connect(halzebo::required<int>(sdf, "ena"));
        in1_.connect(halzebo::required<int>(sdf, "in1"));
        in2_.connect(halzebo::required<int>(sdf, "in2"));
        stall_torque_ = halzebo::required_positive(sdf, "stall_torque");
        no_load_speed_ = halzebo::required_positive(sdf, "no_load_speed");
        joint_ = halzebo::required_joint(sdf, model, ecm);
        joint_.EnableVelocityCheck(ecm);
    }

    // Veri sayfası, Şekil 6:
    //   ENA yüksek, IN1 ile IN2 farklı: motor döner
    //   ENA yüksek, IN1 ile IN2 aynı:   motorun uçları kısa devre, frenler
    //   ENA düşük:                      motor boşta, tork yok
    // PWM'de motor bu durumlar arasında gidip gelir; tork, geçen sürelerle ağırlıklı ortalamadır.
    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto velocity = joint_.Velocity(ecm);  // İlk adımda henüz boştur
        const double speed = velocity && !velocity->empty() ? (*velocity)[0] : 0.0;
        const double voltage = in1_.duty() - in2_.duty();  // Motorun uçlarında, -1..1
        const double torque = stall_torque_ * (voltage - speed / no_load_speed_);
        joint_.SetForce(ecm, {ena_.duty() * torque});
    }

private:
    halzebo::board::Pin ena_, in1_, in2_;
    double stall_torque_ = 0.0;
    double no_load_speed_ = 0.0;
    gz::sim::Joint joint_;
};
HALZEBO_COMPONENT(HalzeboL298n)

}  // namespace
