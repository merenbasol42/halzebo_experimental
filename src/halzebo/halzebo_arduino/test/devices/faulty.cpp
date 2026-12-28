/// Bozuk komponent; neresinin bozuk olduğunu <fault> söyler.

#include <cmath>
#include <stdexcept>
#include <string>

#include "halzebo/component.hpp"

namespace {

class Faulty : public halzebo::Component {
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        fault_ = sdf.Get<std::string>("fault", "").first;
        pin_.connect(halzebo::required<int>(sdf, "pin"));
        led_.connect(13);
        led_.on_change([this](const halzebo::board::Change&) {
            if (fault_ == "callback") {
                throw std::runtime_error("haber alırken hata");
            }
        });
        if (fault_ == "connected_twice") {
            pin_.connect(31);
        }
        if (fault_ != "late_write") {
            pin_.write(false);
        }
    }

    void update(gz::sim::EntityComponentManager&) override
    {
        pin_.write(false);
        if (fault_ == "nan") {
            pin_.write_analog(std::nan(""));
        }
        if (fault_ == "unconnected") {
            other_.level();
        }
        if (fault_ == "late_connect") {
            other_.connect(31);
        }
    }

    std::string fault_;
    halzebo::board::Pin pin_, led_, other_;
};
HALZEBO_COMPONENT(Faulty)

using Twin = Faulty;
HALZEBO_COMPONENT(Twin)
namespace again {
HALZEBO_COMPONENT(Twin)
}

}  // namespace
