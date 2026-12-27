/// @file component.hpp
/// @brief Karta takılan komponenti yazmak için: motor sürücüsü, enkoder, anahtar, sensör...
///
/// Komponent iki yanı birleştirir: kartın pinleri halzebo::board'dan, robotun eklemleri Gazebo'nun
/// kendi arayüzünden (gz::sim) gelir. Eklemi, pini yüksekken sabit torkla iten bir komponent:
///
///     class Pusher : public halzebo::Component {
///         void configure(const sdf::Element& sdf, const gz::sim::Model& model,
///                        gz::sim::EntityComponentManager& ecm) override
///         {
///             pin_.connect(halzebo::required<int>(sdf, "pin"));
///             joint_ = halzebo::required_joint(sdf, model, ecm);
///             force_ = sdf.Get<double>("force", 0.5).first;   // yazılmazsa 0.5
///         }
///
///         void update(gz::sim::EntityComponentManager& ecm) override
///         {
///             joint_.SetForce(ecm, {pin_.level() ? force_ : 0.0});
///         }
///
///         halzebo::board::Pin pin_;
///         gz::sim::Joint joint_;
///         double force_ = 0.0;
///     };
///     HALZEBO_COMPONENT(Pusher)
///
/// Karta, model dosyasında Halzebo'nun <plugin>'i içinde takılır; her <component> ayrı bir nesnedir:
///
///     <component type="Pusher"> <pin>4</pin> <joint>arm_joint</joint> </component>
///
/// I2C ve SPI çipleri de komponenttir; uçları halzebo/i2c.hpp ve halzebo/spi.hpp'dedir.
///
/// Dosya halzebo_add_sketch'e DEVICES ile verilir. Kod onu görmez, gerçek karta gitmez.

#pragma once

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <sdf/Element.hh>

#include "halzebo/board.hpp"
#include "halzebo/component_port.hpp"
#include "halzebo/fields.hpp"

namespace halzebo {

/// configure() ve update() içinde atılan std::exception eklentinin hata iletisi olur: kod durur,
/// Gazebo açık kalır.
class Component : public ComponentPort {
public:
    /// Açılışta bir kez, fizikten ve koddan önce. `sdf`, model dosyasındaki <component>'tir: alanları
    /// burada okunur, pinler takılır, eklemler aranır. Pine yazan komponent ilk seviyeyi de burada
    /// verir.
    virtual void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                           gz::sim::EntityComponentManager& ecm) = 0;

    /// Her fizik adımında bir kez, koddan önce. period_us'den etkilenmez. Gazebo torku yalnızca bir
    /// adım uygular; motor onu her çağrıda yeniden vermelidir.
    virtual void update(gz::sim::EntityComponentManager&) {}

private:
    void configure_from(const void* sdf, std::uint64_t model, void* ecm) final
    {
        configure(*static_cast<const sdf::Element*>(sdf), gz::sim::Model(model),
                  *static_cast<gz::sim::EntityComponentManager*>(ecm));
    }
    void update_from(void* ecm) final
    {
        update(*static_cast<gz::sim::EntityComponentManager*>(ecm));
    }
};

/// <joint> alanında adı yazılı eklem. Modelde yoksa hata, olanları sayar.
inline gz::sim::Joint required_joint(const sdf::Element& sdf, const gz::sim::Model& model,
                                     const gz::sim::EntityComponentManager& ecm)
{
    const auto name = required<std::string>(sdf, "joint");
    const gz::sim::Joint joint(model.JointByName(ecm, name));
    if (joint.Valid(ecm)) {
        return joint;
    }
    std::string names;
    for (const auto entity : model.Joints(ecm)) {
        names += (names.empty() ? "" : ", ") + gz::sim::Joint(entity).Name(ecm).value_or("?");
    }
    throw std::runtime_error("modelde '" + name + "' eklemi yok. Modeldeki eklemler: " + names);
}

}  // namespace halzebo

/// Sınıfı, model dosyasında <component type="Type"> yazılabilir yapar. Sınıfın .cpp'sinde, sınıfla
/// aynı ad alanında bulunmalıdır.
#define HALZEBO_COMPONENT(Type)                                                          \
    [[maybe_unused]] static const bool halzebo_registered_##Type =                       \
        (::halzebo::register_component(                                                  \
             #Type, []() -> std::unique_ptr<::halzebo::ComponentPort> {                  \
                 return std::make_unique<Type>();                                        \
             }),                                                                         \
         true);
