/// @file System.cc
/// @brief Halzebo'nun Gazebo giriş noktası: MCU uygulamasını simülasyon zamanıyla çalıştırır,
///        HAL çağrılarını motor sürücüsü ve enkoder modelleriyle eklemlere bağlar.
///
/// Bu paket robottan habersiz kalmalıdır; robota özgü eklem, topic ve pin adları buraya
/// yazılmaz, SDF ve yapılandırma dosyası üzerinden gelir:
///
///     <plugin filename="halzebo-system" name="halzebo::System">
///       <config>halzebo.yaml</config>     (göreli yol, bu model dosyasının klasörüne göredir)
///       <serial>/tmp/robot-mcu</serial>   (isteğe bağlı: Edge'in açacağı seri port)
///       <component type="L298n">...</component>   (projenin yazdığı komponent; istenen sayıda)
///     </plugin>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/visual.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Material.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/SourceFilePath.hh>
#include <gz/sim/components/VisualCmd.hh>
#include <gz/transport/Node.hh>

#include "App.hh"
#include "Config.hh"
#include "Motor.hh"
#include "SerialPort.hh"

namespace halzebo {
namespace {

using std::chrono::duration_cast;
using std::chrono::microseconds;
using std::chrono::steady_clock;

struct Motor {
    gz::sim::Entity joint;
    PwmDirPins driver;
    MotorSpec spec;
};

struct Encoder {
    gz::sim::Entity joint;
    double ticks_per_rev;
    std::optional<EncoderPins> pins;
    std::int32_t ticks = 0;
};

struct Input {
    explicit Input(InputConfig input_config) : config(std::move(input_config)) {}

    InputConfig config;
    gz::sim::Entity joint = gz::sim::kNullEntity;
    std::atomic<bool> received{false};  ///< Konudan son gelen; başka iş parçacığı yazar
    bool level = false;                 ///< MCU'nun gördüğü; adım içinde değişmez
};

struct Output {
    bool level = false;
    std::optional<bool> shown;  ///< Gazebo'da son gösterilen seviye
    gz::sim::Entity visual = gz::sim::kNullEntity;
    gz::msgs::Material material;  ///< Görselin model dosyasındaki malzemesi
    gz::transport::Node::Publisher publisher;
};

/// Eklemin ilk serbestlik derecesi. Fizik ilk adımını atana dek değer yoktur, 0 sayılır.
template <typename Component>
double joint_value(const gz::sim::EntityComponentManager& ecm, gz::sim::Entity joint)
{
    const auto* component = ecm.Component<Component>(joint);
    return component && !component->Data().empty() ? component->Data()[0] : 0.0;
}

gz::sim::Entity find_joint(
    const gz::sim::Model& model, const gz::sim::EntityComponentManager& ecm,
    const std::string& name)
{
    const auto joint = model.JointByName(ecm, name);
    if (joint != gz::sim::kNullEntity) {
        return joint;
    }
    std::string names;
    for (const auto entity : model.Joints(ecm)) {
        names += (names.empty() ? "" : ", ") +
                 ecm.ComponentData<gz::sim::components::Name>(entity).value_or("?");
    }
    throw std::runtime_error("'" + model.Name(ecm) + "' modelinde '" + name +
                             "' eklemi yok. Modeldeki eklemler: " + names);
}

gz::sim::Entity find_visual(
    const gz::sim::Model& model, const gz::sim::EntityComponentManager& ecm,
    const std::string& name)
{
    std::string names;
    for (const auto link : model.Links(ecm)) {
        for (const auto entity : gz::sim::Link(link).Visuals(ecm)) {
            const auto visual =
                ecm.ComponentData<gz::sim::components::Name>(entity).value_or("?");
            if (visual == name) {
                return entity;
            }
            names += (names.empty() ? "" : ", ") + visual;
        }
    }
    throw std::runtime_error("'" + model.Name(ecm) + "' modelinde '" + name +
                             "' görseli yok. Modeldeki görseller: " + names);
}

/// LED yanarken kendi rengiyle parlar, sönükken aynı rengin koyusudur.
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

}  // namespace

class System : public gz::sim::System,
               public gz::sim::ISystemConfigure,
               public gz::sim::ISystemPreUpdate {
public:
    void Configure(
        const gz::sim::Entity& entity,
        const std::shared_ptr<const sdf::Element>& sdf,
        gz::sim::EntityComponentManager& ecm,
        gz::sim::EventManager&) override
    {
        guard([&] { setup(gz::sim::Model(entity), *sdf, ecm); });
    }

    void PreUpdate(
        const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
    {
        if (failed_ || info.paused || !ecm.HasEntity(model_)) {
            return;
        }
        const bool booting = !boot_time_;
        if (booting && !guard([&] { check_period(info.dt); })) {
            return;
        }
        if (booting) {
            boot_time_ = info.simTime;
        }

        now_ = info.simTime - *boot_time_;
        if (!guard([&] { app_->update_components(&ecm); })) {
            return;
        }
        if (booting) {
            read_sensors(ecm);
            app_->init();
        }
        if (now_ >= next_step_) {
            read_sensors(ecm);
            app_->step();
            next_step_ += period_;
            show_outputs(ecm);
        }

        // Uygulama seyrek çalışsa da motor modeli her fizik adımında güncel hızı görür
        for (const auto& motor : motors_) {
            const double duty =
                pwm_dir_duty(pwm_.at(motor.driver.pwm), outputs_.at(motor.driver.dir).level);
            const double speed =
                joint_value<gz::sim::components::JointVelocity>(ecm, motor.joint);
            ecm.SetComponentData<gz::sim::components::JointForceCmd>(
                motor.joint, {motor_torque(motor.spec, duty, speed)});
        }
    }

private:
    void setup(
        const gz::sim::Model& model, const sdf::Element& sdf,
        gz::sim::EntityComponentManager& ecm)
    {
        if (!model.Valid(ecm)) {
            throw std::runtime_error("eklenti bir <model> altına eklenmeli");
        }
        if (!sdf.HasElement("config")) {
            throw std::runtime_error("<config> eksik: yapılandırma dosyasının yolu yazılmalı");
        }
        model_ = model.Entity();
        // Mutlak yol, birleştirmede olduğu gibi kalır
        const auto file = ecm.ComponentData<gz::sim::components::SourceFilePath>(model.Entity());
        const auto folder = std::filesystem::path(file.value_or("")).parent_path();
        const Config config = load_config((folder / sdf.Get<std::string>("config")).string());
        period_ = microseconds(config.period_us);

        for (const auto& motor : config.motors) {
            const auto joint = find_joint(model, ecm, motor.joint);
            ecm.CreateComponent(joint, gz::sim::components::JointVelocity());
            motors_.push_back({joint, motor.driver, motor.spec});
            pwm_[motor.driver.pwm] = 0.0;
            outputs_[motor.driver.dir];
        }
        for (const auto& encoder : config.encoders) {
            const auto joint = find_joint(model, ecm, encoder.joint);
            ecm.CreateComponent(joint, gz::sim::components::JointPosition());
            encoders_.push_back({joint, encoder.ticks_per_rev, encoder.pins});
        }
        for (const auto& config_input : config.inputs) {
            auto& input = inputs_.try_emplace(config_input.pin, config_input).first->second;
            if (input.config.topic.empty()) {
                input.joint = find_joint(model, ecm, input.config.joint);
                ecm.CreateComponent(input.joint, gz::sim::components::JointPosition());
            } else {
                const std::function<void(const gz::msgs::Boolean&)> receive =
                    [&input](const gz::msgs::Boolean& message) { input.received = message.data(); };
                if (!node_.Subscribe(input.config.topic, receive)) {
                    throw std::runtime_error("'" + input.config.topic + "' konusu dinlenemedi");
                }
            }
        }
        for (const auto& config_output : config.outputs) {
            auto& output = outputs_[config_output.pin];
            if (!config_output.visual.empty()) {
                output.visual = find_visual(model, ecm, config_output.visual);
                output.material = gz::sim::convert<gz::msgs::Material>(
                    ecm.ComponentData<gz::sim::components::Material>(output.visual)
                        .value_or(sdf::Material()));
            }
            if (!config_output.topic.empty()) {
                output.publisher = node_.Advertise<gz::msgs::Boolean>(config_output.topic);
                if (!output.publisher) {
                    throw std::runtime_error("'" + config_output.topic + "' konusu açılamadı");
                }
            }
        }
        if (sdf.HasElement("serial")) {
            serial_ = std::make_unique<SerialPort>(sdf.Get<std::string>("serial"));
        }
        app_ = std::make_unique<App>(config.app, host());
        for (auto part = sdf.FindElement("component"); part;
             part = part->GetNextElement("component")) {
            if (!part->HasAttribute("type")) {
                throw std::runtime_error("<component> elemanında 'type' eksik");
            }
            app_->add_component(part->Get<std::string>("type"), part.get(), model_, &ecm);
        }
        app_->check_wiring();
        // Sensörler eksik gövde gibi hataları burada bildirir, ölçülecekleri fizikten önce ister
        app_->update(&ecm, model_);

        gzmsg << "[halzebo] '" << model.Name(ecm) << "' modelinde " << config.app
              << " çalışıyor: " << motors_.size() << " motor, " << encoders_.size()
              << " enkoder, " << inputs_.size() << " giriş, " << config.outputs.size()
              << " çıkış, " << config.period_us
              << " us aralıkla." << std::endl;
    }

    /// `work` istisna atarsa nedenini yazar, uygulamayı durdurur ve false döner.
    template <typename Work>
    bool guard(const Work& work)
    {
        try {
            work();
            return true;
        } catch (const std::exception& error) {
            gzerr << "[halzebo] " << error.what() << "\n[halzebo] MCU uygulaması çalışmıyor."
                  << std::endl;
        }
        // app_ burada yok edilmez: komponentlerin Gazebo'ya verdiği veriler .so'daki kodu kullanıyor
        // olabilir, .so kapanırsa Gazebo çöker
        failed_ = true;
        serial_.reset();
        return false;
    }

    /// Adım süresi ancak ilk fizik adımında bellidir.
    void check_period(steady_clock::duration dt) const
    {
        // Tam bölünmezse uygulama düzensiz aralıklarla çalışırdı
        if (period_ % dt != steady_clock::duration::zero()) {
            throw std::runtime_error(
                "period_us (" + std::to_string(duration_cast<microseconds>(period_).count()) +
                "), fizik adımının (" + std::to_string(duration_cast<microseconds>(dt).count()) +
                " us) tam katı olmalı.");
        }
    }

    void read_sensors(gz::sim::EntityComponentManager& ecm)
    {
        for (auto& encoder : encoders_) {
            encoder.ticks = encoder_ticks(
                joint_value<gz::sim::components::JointPosition>(ecm, encoder.joint),
                encoder.ticks_per_rev);
        }
        for (auto& [pin, input] : inputs_) {
            if (input.config.topic.empty()) {
                const double position =
                    joint_value<gz::sim::components::JointPosition>(ecm, input.joint);
                input.level = input.config.above ? position > input.config.threshold
                                                 : position < input.config.threshold;
            } else {
                input.level = input.received;
            }
        }
        app_->update(&ecm, model_);
    }

    void show_outputs(gz::sim::EntityComponentManager& ecm)
    {
        for (auto& [pin, output] : outputs_) {
            if (output.shown == output.level) {
                continue;
            }
            output.shown = output.level;
            if (output.visual != gz::sim::kNullEntity) {
                gz::msgs::Visual command;
                command.set_id(output.visual);
                *command.mutable_material() = lit(output.material, output.level);
                ecm.SetComponentData<gz::sim::components::VisualCmd>(output.visual, command);
                ecm.SetChanged(output.visual, gz::sim::components::VisualCmd::typeId,
                               gz::sim::ComponentState::OneTimeChange);
            }
            if (output.publisher) {
                gz::msgs::Boolean message;
                message.set_data(output.level);
                output.publisher.Publish(message);
            }
        }
    }

    halzebo_host_t host()
    {
        // Uygulama yalnızca PreUpdate içinde, fizik ile aynı iş parçacığında çalışır;
        // bu yüzden kilit gerekmez.
        halzebo_host_t host;
        host.context = this;
        host.period_us = static_cast<std::uint32_t>(duration_cast<microseconds>(period_).count());
        host.pwm_write = [](void* self, std::uint8_t channel, float duty) {
            auto& pwm = static_cast<System*>(self)->pwm_;
            if (const auto found = pwm.find(channel); found != pwm.end()) {
                found->second = duty;
            } else {
                static_cast<System*>(self)->warn_unwired("PWM kanalı", channel, "motors");
            }
        };
        host.gpio_write = [](void* self, std::uint8_t pin, bool level) {
            auto& outputs = static_cast<System*>(self)->outputs_;
            if (const auto found = outputs.find(pin); found != outputs.end()) {
                found->second.level = level;
            } else {
                static_cast<System*>(self)->warn_unwired("çıkış pini", pin, "outputs");
            }
        };
        host.gpio_read = [](void* self, std::uint8_t pin) {
            const auto& inputs = static_cast<System*>(self)->inputs_;
            if (const auto found = inputs.find(pin); found != inputs.end()) {
                return found->second.level;
            }
            const auto& outputs = static_cast<System*>(self)->outputs_;
            if (const auto found = outputs.find(pin); found != outputs.end()) {
                return found->second.level;
            }
            static_cast<System*>(self)->warn_unwired("giriş pini", pin, "inputs");
            return false;
        };
        host.encoder_ticks = [](void* self, std::uint8_t id) -> std::int32_t {
            const auto& encoders = static_cast<System*>(self)->encoders_;
            if (id < encoders.size()) {
                return encoders[id].ticks;
            }
            static_cast<System*>(self)->warn_unwired("enkoder", id, "encoders");
            return 0;
        };
        host.time_us = [](void* self) {
            return static_cast<std::uint32_t>(
                duration_cast<microseconds>(static_cast<System*>(self)->now_).count());
        };
        host.serial_read = [](void* self, std::uint8_t* data, std::size_t size) {
            auto& serial = static_cast<System*>(self)->serial_;
            return serial ? serial->read(data, size) : 0;
        };
        host.serial_write = [](void* self, const std::uint8_t* data, std::size_t size) {
            auto& serial = static_cast<System*>(self)->serial_;
            return serial ? serial->write(data, size) : 0;
        };
        host.pin_uses = [](void* self, std::uint8_t number) {
            const auto& system = *static_cast<System*>(self);
            return static_cast<std::uint8_t>(
                (system.pwm_.count(number) ? HALZEBO_PIN_PWM : 0) |
                (system.outputs_.count(number) ? HALZEBO_PIN_OUTPUT : 0) |
                (system.inputs_.count(number) ? HALZEBO_PIN_INPUT : 0));
        };
        host.encoder_pins = [](void* self, std::uint8_t id, std::uint8_t* a, std::uint8_t* b) {
            const auto& encoders = static_cast<System*>(self)->encoders_;
            if (id >= encoders.size()) {
                return false;
            }
            const EncoderPins pins = encoders[id].pins.value_or(EncoderPins{0, 0});
            *a = pins.a;
            *b = pins.b;
            return true;
        };
        return host;
    }

    /// Her numara için bir kez uyarır. `list`: halzebo.yaml'da eksik olanın yazılacağı liste
    void warn_unwired(const char* kind, int id, const char* list)
    {
        if (warned_.emplace(list, id).second) {
            gzerr << "[halzebo] Uygulama " << id << " numaralı " << kind
                  << " ile çalışmak istedi, yapılandırmada öyle bir " << kind
                  << " yok; '" << list << "' listesine ekleyin ya da pini bir komponente takın."
                  << std::endl;
        }
    }

    gz::sim::Entity model_ = gz::sim::kNullEntity;
    std::vector<Motor> motors_;
    std::vector<Encoder> encoders_;
    // MCU'nun kanal ve pinleri. Yalnızca yapılandırmada bir şeye bağlı olanlar bulunur
    std::map<std::uint8_t, double> pwm_;
    std::map<std::uint8_t, Output> outputs_;  ///< Motor sürücülerinin yön pinleri de buradadır
    std::map<std::uint8_t, Input> inputs_;
    gz::transport::Node node_;  // inputs_'tan önce yıkılmalı: abonelikler ona yazar
    std::unique_ptr<SerialPort> serial_;
    std::unique_ptr<App> app_;
    bool failed_ = false;  ///< Uygulama kurulamadı ya da hata verdi, artık çağrılmaz
    std::set<std::pair<std::string, int>> warned_;  ///< Uyarısı yazılmış liste ve numaralar

    steady_clock::duration period_{};
    std::optional<steady_clock::duration> boot_time_;
    steady_clock::duration now_{};        ///< Açılıştan beri geçen simülasyon süresi
    steady_clock::duration next_step_{};
};

}  // namespace halzebo

GZ_ADD_PLUGIN(
    halzebo::System, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
