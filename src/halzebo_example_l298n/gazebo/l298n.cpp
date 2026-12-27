/// Simüle L298N ve ucundaki DC motor. Yalnızca simülasyonda derlenir. Kendi komponentiniz için
/// kopyalayın; Halzebo'nun içinde bu dosyayla ilgili hiçbir satır yoktur.
///
/// Pinler ve motorun değerleri burada değil, arm.sdf'teki <component>'tedir.

#include <stdexcept>
#include <string>

#include <gz/sim/Joint.hh>

#include "halzebo/component.hpp"

namespace {

class L298n : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        ena_.connect(halzebo::required<int>(sdf, "ena"));
        in1_.connect(halzebo::required<int>(sdf, "in1"));
        in2_.connect(halzebo::required<int>(sdf, "in2"));
        stall_torque_ = halzebo::required<double>(sdf, "stall_torque");
        no_load_speed_ = halzebo::required<double>(sdf, "no_load_speed");
        if (!(no_load_speed_ > 0.0)) {
            throw std::runtime_error("<no_load_speed> sıfırdan büyük olmalı");
        }

        const auto name = halzebo::required<std::string>(sdf, "joint");
        joint_ = gz::sim::Joint(model.JointByName(ecm, name));
        if (!joint_.Valid(ecm)) {
            throw std::runtime_error("modelde '" + name + "' eklemi yok");
        }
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
HALZEBO_COMPONENT(L298n)

}  // namespace
