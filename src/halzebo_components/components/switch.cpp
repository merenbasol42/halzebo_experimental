/// Sınır anahtarı: eklem eşiği geçince pin yükselir.
///
///     <component type="HalzeboSwitch">
///       <pin>4</pin>
///       <joint>lift_joint</joint>
///       <above>0.30</above>    <!-- rad ya da m; altındayken yüksek olsun isterseniz: <below> -->
///     </component>

#include <stdexcept>

#include <gz/sim/Joint.hh>

#include "halzebo/component.hpp"

namespace {

class HalzeboSwitch : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        pin_.connect(halzebo::required<int>(sdf, "pin"));
        above_ = sdf.HasElement("above");
        if (above_ == sdf.HasElement("below")) {
            throw std::runtime_error("<above> ve <below> alanlarından tam olarak biri yazılmalı");
        }
        threshold_ = halzebo::required<double>(sdf, above_ ? "above" : "below");
        joint_ = halzebo::required_joint(sdf, model, ecm);
        joint_.EnablePositionCheck(ecm);
        pin_.write(pressed(0.0));  // Gazebo konumu ilk fizik adımında hesaplar, o ana dek 0 sayılır
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto position = joint_.Position(ecm);
        if (position && !position->empty()) {
            pin_.write(pressed((*position)[0]));
        }
    }

private:
    bool pressed(double position) const
    {
        return above_ ? position > threshold_ : position < threshold_;
    }

    halzebo::board::Pin pin_;
    bool above_ = true;
    double threshold_ = 0.0;
    gz::sim::Joint joint_;
};
HALZEBO_COMPONENT(HalzeboSwitch)

}  // namespace
