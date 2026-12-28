/// A/B enkoder:
///
///     <component type="HalzeboEncoder">
///       <a>2</a>                               <!-- eklem artı yönde dönerken A, B'den önce yükselir -->
///       <b>3</b>
///       <joint>arm_joint</joint>
///       <ticks_per_rev>4000</ticks_per_rev>    <!-- eklemin bir turunda A ve B'deki kenarların toplamı -->
///     </component>

#include <cmath>
#include <cstdint>
#include <optional>

#include <gz/sim/Joint.hh>

#include "halzebo/component.hpp"

namespace {

class HalzeboEncoder : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        a_.connect(halzebo::required<int>(sdf, "a"));
        b_.connect(halzebo::required<int>(sdf, "b"));
        ticks_per_rev_ = halzebo::required_positive(sdf, "ticks_per_rev");
        joint_ = halzebo::required_joint(sdf, model, ecm);
        joint_.EnablePositionCheck(ecm);
        a_.write(false);
        b_.write(false);
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto position = joint_.Position(ecm);
        if (!position || position->empty()) {
            return;  // Gazebo konumu ilk fizik adımında hesaplar
        }
        const auto now = static_cast<std::int64_t>(
            std::floor((*position)[0] / (2.0 * M_PI) * ticks_per_rev_));
        if (!ticks_) {
            ticks_ = now;  // Eklemin açılışta bulunduğu yer hareket değildir
        }
        // Her tik bir uçta bir kenardır; kod hepsini sırasıyla görür
        while (*ticks_ != now) {
            const bool forward = now > *ticks_;
            *ticks_ += forward ? 1 : -1;
            halzebo::board::Pin& pin = (a_.level() == b_.level()) == forward ? a_ : b_;
            pin.write(!pin.level());
        }
    }

private:
    halzebo::board::Pin a_, b_;
    double ticks_per_rev_ = 0.0;
    gz::sim::Joint joint_;
    std::optional<std::int64_t> ticks_;  ///< Koda bildirilen konum
};
HALZEBO_COMPONENT(HalzeboEncoder)

}  // namespace
