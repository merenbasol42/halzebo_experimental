/// Simüle AS5600: milin ucundaki mıknatısın açısını ölçen I2C çipi. Bir turu 4096'ya böler, kaç tur
/// atıldığını bilmez.
///
///     <component type="HalzeboAs5600">
///       <joint>arm_joint</joint>   <!-- mıknatısın takılı olduğu eklem; 0 radyanda 0 okunur -->
///     </component>
///
/// Eklem artı yönde dönerken sayı artar; gerçek çipte yönü DIR ucu seçer. Yalnızca açı ve mıknatıs
/// durumu vardır: ZPOS, CONF gibi ayar yazmaçlarına dokunan kod terminalde uyarı görür.

#include <cmath>

#include <gz/sim/Joint.hh>

#include "halzebo/component.hpp"
#include "halzebo/i2c.hpp"

namespace {

class HalzeboAs5600 : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        registers_.connect(0x36);  // Çipin adresi değiştirilemez
        registers_.set(0x0B, 0x20);  // STATUS: mıknatıs var
        joint_ = halzebo::required_joint(sdf, model, ecm);
        joint_.EnablePositionCheck(ecm);
        measure(0.0);  // Gazebo konumu ilk fizik adımında hesaplar, o ana dek 0 sayılır
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto position = joint_.Position(ecm);
        if (position && !position->empty()) {
            measure((*position)[0]);
        }
    }

private:
    void measure(double position)
    {
        const double turns = position / (2.0 * M_PI);
        const double turn = turns - std::floor(turns);  // Eksi açıda da 0..1
        const int count = static_cast<int>(turn * 4096) % 4096;
        registers_.set_be16(0x0C, {double(count), double(count)});  // RAW ANGLE ve ANGLE
    }

    halzebo::board::I2cRegisters registers_;
    gz::sim::Joint joint_;
};
HALZEBO_COMPONENT(HalzeboAs5600)

}  // namespace
