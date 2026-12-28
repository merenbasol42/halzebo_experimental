/// LED ya da röle: pinin seviyesini Gazebo'da gösterir. <visual> ile <topic>'ten en az biri yazılır.
///
///     <component type="HalzeboLed">
///       <pin>13</pin>
///       <visual>led</visual>     <!-- modeldeki bu görsel, pin yüksekken parlar -->
///       <topic>/led</topic>      <!-- gz topic -e -t /led: açılıştaki ve değişen seviyeler -->
///     </component>

#include <optional>
#include <stdexcept>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/material.pb.h>
#include <gz/msgs/visual.pb.h>
#include <gz/sim/Conversions.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/components/Material.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/VisualCmd.hh>
#include <gz/transport/Node.hh>

#include "halzebo/component.hpp"

namespace {

using gz::sim::components::VisualCmd;

gz::sim::Entity find_visual(const std::string& name, const gz::sim::Model& model,
                            const gz::sim::EntityComponentManager& ecm)
{
    std::string names;
    for (const auto link : model.Links(ecm)) {
        for (const auto visual : gz::sim::Link(link).Visuals(ecm)) {
            const auto found =
                ecm.ComponentData<gz::sim::components::Name>(visual).value_or("?");
            if (found == name) {
                return visual;
            }
            names += (names.empty() ? "" : ", ") + found;
        }
    }
    throw std::runtime_error("modelde '" + name + "' görseli yok. Modeldeki görseller: " + names);
}

/// Yanarken kendi rengiyle parlar, sönükken aynı rengin koyusudur
gz::msgs::Material lit(gz::msgs::Material material, bool on)
{
    const auto color = material.diffuse();
    const auto scale = [&color](gz::msgs::Color& out, float factor) {
        out.set_r(color.r() * factor);
        out.set_g(color.g() * factor);
        out.set_b(color.b() * factor);
        out.set_a(color.a());
    };
    scale(*material.mutable_ambient(), on ? 1.0f : 0.2f);
    scale(*material.mutable_diffuse(), on ? 1.0f : 0.2f);
    scale(*material.mutable_emissive(), on ? 1.0f : 0.0f);
    return material;
}

class HalzeboLed : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        pin_.connect(halzebo::required<int>(sdf, "pin"));
        if (!sdf.HasElement("visual") && !sdf.HasElement("topic")) {
            throw std::runtime_error("<visual> ya da <topic> yazılmalı");
        }
        if (sdf.HasElement("visual")) {
            visual_ = find_visual(halzebo::required<std::string>(sdf, "visual"), model, ecm);
            material_ = gz::sim::convert<gz::msgs::Material>(
                ecm.ComponentData<gz::sim::components::Material>(visual_)
                    .value_or(sdf::Material()));
        }
        if (sdf.HasElement("topic")) {
            const auto topic = halzebo::required<std::string>(sdf, "topic");
            publisher_ = node_.Advertise<gz::msgs::Boolean>(topic);
            if (!publisher_) {
                throw std::runtime_error("'" + topic + "' konusu açılamadı");
            }
        }
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const bool level = pin_.level();
        if (shown_ == level) {
            return;
        }
        shown_ = level;
        if (visual_ != gz::sim::kNullEntity) {
            gz::msgs::Visual command;
            command.set_id(visual_);
            *command.mutable_material() = lit(material_, level);
            ecm.SetComponentData<VisualCmd>(visual_, command);
            ecm.SetChanged(visual_, VisualCmd::typeId, gz::sim::ComponentState::OneTimeChange);
        }
        if (publisher_) {
            gz::msgs::Boolean message;
            message.set_data(level);
            publisher_.Publish(message);
        }
    }

private:
    halzebo::board::Pin pin_;
    std::optional<bool> shown_;  ///< Gazebo'da son gösterilen seviye
    gz::sim::Entity visual_ = gz::sim::kNullEntity;
    gz::msgs::Material material_;  ///< Görselin model dosyasındaki malzemesi
    gz::transport::Node node_;
    gz::transport::Node::Publisher publisher_;
};
HALZEBO_COMPONENT(HalzeboLed)

}  // namespace
