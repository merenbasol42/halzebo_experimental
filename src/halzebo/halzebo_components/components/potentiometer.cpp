/// Eklemle birlikte dönen (ya da kayan) potansiyometre; kod açıyı analogRead ile okur:
///
///     <component type="HalzeboPotentiometer">
///       <pin>14</pin>               <!-- koddaki A0 -->
///       <joint>arm_joint</joint>
///       <min>-2.36</min>            <!-- rad ya da m: 0 okunan yer -->
///       <max>2.36</max>             <!-- en büyük değerin (1023) okunduğu yer -->
///     </component>

#include <stdexcept>

#include <gz/sim/Joint.hh>

#include "halzebo/component.hpp"

namespace {

class HalzeboPotentiometer : public halzebo::Component {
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
    /// Aralığın dışında uçta kalır
    void measure(double position) { pin_.write_analog((position - min_) / (max_ - min_)); }

    halzebo::board::Pin pin_;
    double min_ = 0.0;
    double max_ = 0.0;
    gz::sim::Joint joint_;
};
HALZEBO_COMPONENT(HalzeboPotentiometer)

}  // namespace
