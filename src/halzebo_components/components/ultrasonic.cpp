/// HC-SR04 ultrasonik mesafe sensörü; kod mesafeyi pulseIn ile okur:
///
///     <component type="HalzeboUltrasonic">
///       <trig>10</trig>
///       <echo>11</echo>
///       <link>base</link>                   <!-- sensörün takılı olduğu gövde -->
///       <pose>0.1 0 0.05 0 0 0</pose>       <!-- isteğe bağlı, gövdeye göre yeri; +x yönüne bakar -->
///     </component>
///
/// Gazebo'daki <collision>'ları görür, <visual>'ları değil. Sensörü robotun kendi <collision>'ının
/// dışına koyun, yoksa onu ölçer.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/sim/components/RaycastData.hh>

#include "halzebo/component.hpp"

namespace {

using gz::sim::components::RaycastData;

// Veri sayfasından: 2 cm - 4 m, 15 derecelik koni, en az 10 us tetik, engel yoksa 38 ms
constexpr double kMinRange = 0.02;
constexpr double kMaxRange = 4.0;
constexpr double kHalfCone = 7.5 * M_PI / 180.0;
constexpr int kConeRays = 8;  // Koninin kenarında; biri de ortasında
constexpr std::uint64_t kMinTriggerUs = 10;
constexpr std::uint64_t kNoEchoUs = 38000;
constexpr double kSoundSpeed = 343.0;        // m/s, 20 derecede
constexpr std::uint64_t kBurstUs = 450;      // Tetikten yankı ucunun yükselmesine, yaklaşık

class HalzeboUltrasonic : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        trig_.connect(halzebo::required<int>(sdf, "trig"));
        echo_.connect(halzebo::required<int>(sdf, "echo"));
        echo_.write(false);
        const auto name = halzebo::required<std::string>(sdf, "link");
        link_ = model.LinkByName(ecm, name);
        if (link_ == gz::sim::kNullEntity) {
            throw std::runtime_error("modelde '" + name + "' gövdesi yok");
        }
        const auto pose = sdf.Get<gz::math::Pose3d>("pose", gz::math::Pose3d::Zero).first;

        // Işınları fizik motoru her adımda ölçer. Aynı gövdede başka bir sensör varsa listesine eklenir
        auto data = ecm.ComponentData<RaycastData>(link_).value_or(
            gz::sim::components::RaycastDataInfo());
        first_ray_ = data.rays.size();
        for (int i = 0; i <= kConeRays; ++i) {
            const double off = i == 0 ? 0.0 : kHalfCone;
            const double around = 2.0 * M_PI * i / kConeRays;
            const gz::math::Vector3d direction(std::cos(off), std::sin(off) * std::cos(around),
                                               std::sin(off) * std::sin(around));
            data.rays.push_back({pose.Pos(), pose.CoordPositionAdd(direction * kMaxRange)});
        }
        ecm.SetComponentData<RaycastData>(link_, data);

        trig_.on_change([this](const halzebo::board::Change& change) {
            if (change.level()) {
                triggered_us_ = change.time_us;
            } else if (change.time_us - triggered_us_ >= kMinTriggerUs &&
                       change.time_us >= busy_until_us_) {
                const std::uint64_t start = change.time_us + kBurstUs;
                busy_until_us_ = start + echo_us();
                echo_.write_at(start, true);
                echo_.write_at(busy_until_us_, false);
            }
        });
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto* data = ecm.Component<RaycastData>(link_);
        distance_ = INFINITY;
        // İlk fizik adımından önce sonuç yoktur; bir şeye değmeyen ışının sonucu NaN'dır
        for (std::size_t i = first_ray_; i <= first_ray_ + kConeRays; ++i) {
            if (i < data->Data().results.size() && data->Data().results[i].fraction >= 0.0) {
                distance_ = std::min(distance_, data->Data().results[i].fraction * kMaxRange);
            }
        }
    }

private:
    /// Sesin gidip gelme süresi
    std::uint64_t echo_us() const
    {
        return std::isinf(distance_)
                   ? kNoEchoUs
                   : static_cast<std::uint64_t>(
                         std::lround(2.0 * std::max(distance_, kMinRange) / kSoundSpeed * 1e6));
    }

    halzebo::board::Pin trig_, echo_;
    gz::sim::Entity link_ = gz::sim::kNullEntity;
    std::size_t first_ray_ = 0;
    double distance_ = INFINITY;
    std::uint64_t triggered_us_ = 0;
    std::uint64_t busy_until_us_ = 0;  ///< Ölçüm sürerken gelen tetik yok sayılır
};
HALZEBO_COMPONENT(HalzeboUltrasonic)

}  // namespace
