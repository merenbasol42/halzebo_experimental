/// Kullanıcının `Motor` adlı komponenti: hazır motorla birlikte derlenebilmelidir. <fail_at>
/// numaralı güncellemede hata verir.

#include <stdexcept>

#include "halzebo/component.hpp"

namespace {

class Motor : public halzebo::Component {
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        fail_at_ = halzebo::required<int>(sdf, "fail_at");
    }

    void update(gz::sim::EntityComponentManager&) override
    {
        if (++updates_ == fail_at_) {
            throw std::runtime_error("motor yandı");
        }
    }

    int fail_at_ = 0;
    int updates_ = 0;
};
HALZEBO_COMPONENT(Motor)

}  // namespace
