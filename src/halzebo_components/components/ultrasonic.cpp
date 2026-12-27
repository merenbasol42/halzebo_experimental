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
#include <gz/sim/Util.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/RaycastData.hh>
#include <gz/sim/config.hh>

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
        // Gazebo 8.16'dan beri ışınlar buna göre yerleştirilir; fizik motoru onu her adımda yeniler
        ecm.SetComponentData<gz::sim::components::WorldPose>(link_, gz::sim::worldPose(link_, ecm));
        request_rays(ecm);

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
        request_rays(ecm);
        const auto& results = ecm.Component<RaycastData>(link_)->Data().results;
        if (results.size() <= first_ray_ + kConeRays) {
            // İlk fizik adımından önce sonuç yoktur; sonra da gelmiyorsa "önü boş" sanılmasın
            if (++updates_without_rays_ > 10) {
                throw std::runtime_error("Gazebo'nun fizik motoru ışınları ölçmüyor");
            }
            return;
        }
        updates_without_rays_ = 0;
        distance_ = INFINITY;
        for (std::size_t i = first_ray_; i <= first_ray_ + kConeRays; ++i) {
            if (results[i].fraction >= 0.0) {  // Bir şeye değmeyen ışınınki NaN'dır
                distance_ = std::min(distance_, results[i].fraction * kMaxRange);
            }
        }
    }

private:
    /// Gazebo 8.16'dan beri ışınlar yalnızca istenen adımda ölçülür; öncekiler hep ölçer
    void request_rays([[maybe_unused]] gz::sim::EntityComponentManager& ecm) const
    {
#if GZ_SIM_MAJOR_VERSION > 8 || GZ_SIM_MINOR_VERSION >= 16
        ecm.SetComponentData<gz::sim::components::NeedsRaycast>(link_, true);
#endif
    }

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
    int updates_without_rays_ = 0;
    double distance_ = INFINITY;
    std::uint64_t triggered_us_ = 0;
    std::uint64_t busy_until_us_ = 0;  ///< Ölçüm sürerken gelen tetik yok sayılır
};
HALZEBO_COMPONENT(HalzeboUltrasonic)

}  // namespace
