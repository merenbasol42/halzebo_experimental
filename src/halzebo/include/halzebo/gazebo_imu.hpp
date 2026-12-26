/// @file gazebo_imu.hpp
/// @brief Simüle IMU. Kendi sensörünü yazacaklar için de örnektir: update() Gazebo'dan
///        ölçer, read() uygulamaya son ölçümü verir.

#pragma once

#include <stdexcept>
#include <string>
#include <utility>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>

#include "halzebo/imu.hpp"

namespace halzebo {

/// Verilen gövdenin (link) başlangıç noktasına takılı, gürültüsüz IMU.
class GazeboImu {
public:
    explicit GazeboImu(std::string link) : link_name_(std::move(link)) {}

    /// Gövde modelde yoksa std::runtime_error atar; eklenti iletiyi yazıp uygulamayı başlatmaz.
    void update(gz::sim::EntityComponentManager& ecm, const gz::sim::Model& model)
    {
        if (!link_.Valid(ecm)) {
            link_ = gz::sim::Link(model.LinkByName(ecm, link_name_));
            if (!link_.Valid(ecm)) {
                throw std::runtime_error("IMU: modelde '" + link_name_ + "' gövdesi yok");
            }
            // Gazebo hız ve ivmeyi yalnızca istenirse hesaplar
            link_.EnableVelocityChecks(ecm);
            link_.EnableAccelerationChecks(ecm);
        }
        const auto rotation = gz::sim::worldPose(link_.Entity(), ecm).Rot();
        const auto gravity = gz::sim::World(gz::sim::worldEntity(ecm)).Gravity(ecm);
        const auto rate = link_.WorldAngularVelocity(ecm);
        const auto acceleration = link_.WorldLinearAcceleration(ecm);
        const auto none = gz::math::Vector3d::Zero;
        sample_.angular_velocity = to_float(rotation.RotateVectorReverse(rate.value_or(none)));
        sample_.acceleration = to_float(rotation.RotateVectorReverse(
            acceleration.value_or(none) - gravity.value_or(none)));
    }

    ImuSample read() const { return sample_; }

private:
    static Vector3 to_float(const gz::math::Vector3d& v)
    {
        return {static_cast<float>(v.X()), static_cast<float>(v.Y()), static_cast<float>(v.Z())};
    }

    std::string link_name_;
    gz::sim::Link link_{gz::sim::kNullEntity};
    ImuSample sample_;
};

}  // namespace halzebo
