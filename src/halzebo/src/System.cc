/// @file System.cc
/// @brief Halzebo'nun Gazebo giriş noktası.
///
/// Şimdilik yalnızca bir iskelet: bağlandığı modeli doğrular ve loglar.
/// Bu paket robottan habersiz kalmalıdır; robota özgü eklem, topic ve pin
/// adları buraya yazılmaz, SDF/yapılandırma üzerinden gelir.

#include <memory>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

namespace halzebo {

class System : public gz::sim::System, public gz::sim::ISystemConfigure {
public:
    void Configure(
        const gz::sim::Entity& entity,
        const std::shared_ptr<const sdf::Element>&,
        gz::sim::EntityComponentManager& ecm,
        gz::sim::EventManager&) override
    {
        const gz::sim::Model model(entity);
        if (!model.Valid(ecm)) {
            gzerr << "[halzebo] Eklenti bir <model> altına eklenmeli." << std::endl;
            return;
        }
        gzmsg << "[halzebo] '" << model.Name(ecm) << "' modeline bağlandı." << std::endl;
    }
};

}  // namespace halzebo

GZ_ADD_PLUGIN(halzebo::System, gz::sim::System, gz::sim::ISystemConfigure)
