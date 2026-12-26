/// @file System.cc
/// @brief Halzebo'nun Gazebo giriş noktası: MCU uygulamasını simülasyon zamanıyla çalıştırır,
///        HAL çağrılarını motor sürücüsü ve enkoder modelleriyle eklemlere bağlar.
///
/// Bu paket robottan habersiz kalmalıdır; robota özgü eklem, topic ve pin adları buraya
/// yazılmaz, SDF ve yapılandırma dosyası üzerinden gelir:
///
///     <plugin filename="halzebo-system" name="halzebo::System">
///       <config>/yol/halzebo.yaml</config>
///       <serial>/tmp/robot-mcu</serial>   (isteğe bağlı: Edge'in açacağı seri port)
///     </plugin>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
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
    std::int32_t ticks = 0;
};

struct Input {
    explicit Input(InputConfig input_config) : config(std::move(input_config)) {}

    InputConfig config;
    gz::sim::Entity joint = gz::sim::kNullEntity;
    std::atomic<bool> received{false};  ///< Konudan son gelen; başka iş parçacığı yazar
    bool level = false;                 ///< MCU'nun gördüğü; adım içinde değişmez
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
        try {
            setup(gz::sim::Model(entity), *sdf, ecm);
        } catch (const std::exception& error) {
            app_.reset();
            serial_.reset();
            gzerr << "[halzebo] " << error.what() << "\n[halzebo] MCU uygulaması çalışmıyor."
                  << std::endl;
        }
    }

    void PreUpdate(
        const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
    {
        if (!app_ || info.paused || !ecm.HasEntity(model_)) {
            return;
        }
        if (!boot_time_ && !boot(info, ecm)) {
            return;
        }

        now_ = info.simTime - *boot_time_;
        if (now_ >= next_step_) {
            read_sensors(ecm);
            app_->step();
            next_step_ += period_;
        }

        // Uygulama seyrek çalışsa da motor modeli her fizik adımında güncel hızı görür
        for (const auto& motor : motors_) {
            const double duty =
                pwm_dir_duty(pwm_.at(motor.driver.pwm), outputs_.at(motor.driver.dir));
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
        const Config config = load_config(sdf.Get<std::string>("config"));
        period_ = microseconds(config.period_us);

        for (const auto& motor : config.motors) {
            const auto joint = find_joint(model, ecm, motor.joint);
            ecm.CreateComponent(joint, gz::sim::components::JointVelocity());
            motors_.push_back({joint, motor.driver, motor.spec});
            pwm_[motor.driver.pwm] = 0.0;
            outputs_[motor.driver.dir] = false;
        }
        for (const auto& encoder : config.encoders) {
            const auto joint = find_joint(model, ecm, encoder.joint);
            ecm.CreateComponent(joint, gz::sim::components::JointPosition());
            encoders_.push_back({joint, encoder.ticks_per_rev});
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
        if (sdf.HasElement("serial")) {
            serial_ = std::make_unique<SerialPort>(sdf.Get<std::string>("serial"));
        }
        app_ = std::make_unique<App>(config.app, host());
        // Sensörler eksik gövde gibi hataları burada bildirir, ölçülecekleri fizikten önce ister
        app_->update(&ecm, model_);

        gzmsg << "[halzebo] '" << model.Name(ecm) << "' modelinde " << config.app
              << " çalışıyor: " << motors_.size() << " motor, " << encoders_.size()
              << " enkoder, " << inputs_.size() << " giriş, " << config.period_us
              << " us aralıkla." << std::endl;
    }

    /// İlk fizik adımında çağrılır: adım süresi ancak burada bellidir.
    bool boot(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm)
    {
        // Tam bölünmezse uygulama düzensiz aralıklarla çalışırdı
        if (period_ % info.dt != steady_clock::duration::zero()) {
            gzerr << "[halzebo] period_us (" << duration_cast<microseconds>(period_).count()
                  << "), fizik adımının (" << duration_cast<microseconds>(info.dt).count()
                  << " us) tam katı olmalı.\n[halzebo] MCU uygulaması çalışmıyor." << std::endl;
            app_.reset();
            serial_.reset();
            return false;
        }
        boot_time_ = info.simTime;
        read_sensors(ecm);
        app_->init();
        return true;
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

    halzebo_host_t host()
    {
        // Uygulama yalnızca PreUpdate içinde, fizik ile aynı iş parçacığında çalışır;
        // bu yüzden kilit gerekmez.
        halzebo_host_t host;
        host.context = this;
        host.pwm_write = [](void* self, std::uint8_t channel, float duty) {
            auto& pwm = static_cast<System*>(self)->pwm_;
            if (const auto found = pwm.find(channel); found != pwm.end()) {
                found->second = duty;
            } else {
                static_cast<System*>(self)->warn_unwired("PWM kanalı", channel);
            }
        };
        host.gpio_write = [](void* self, std::uint8_t pin, bool level) {
            auto& outputs = static_cast<System*>(self)->outputs_;
            if (const auto found = outputs.find(pin); found != outputs.end()) {
                found->second = level;
            } else {
                static_cast<System*>(self)->warn_unwired("çıkış pini", pin);
            }
        };
        host.gpio_read = [](void* self, std::uint8_t pin) {
            const auto& inputs = static_cast<System*>(self)->inputs_;
            if (const auto found = inputs.find(pin); found != inputs.end()) {
                return found->second.level;
            }
            const auto& outputs = static_cast<System*>(self)->outputs_;
            if (const auto found = outputs.find(pin); found != outputs.end()) {
                return found->second;
            }
            static_cast<System*>(self)->warn_unwired("pin", pin);
            return false;
        };
        host.encoder_ticks = [](void* self, std::uint8_t id) -> std::int32_t {
            const auto& encoders = static_cast<System*>(self)->encoders_;
            if (id < encoders.size()) {
                return encoders[id].ticks;
            }
            static_cast<System*>(self)->warn_unwired("enkoder", id);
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
        return host;
    }

    void warn_unwired(const char* kind, int id)
    {
        if (!warned_) {
            warned_ = true;
            gzerr << "[halzebo] Uygulama " << id << " numaralı " << kind
                  << " ile çalışmak istedi, yapılandırmada öyle bir " << kind << " yok."
                  << std::endl;
        }
    }

    gz::sim::Entity model_ = gz::sim::kNullEntity;
    std::vector<Motor> motors_;
    std::vector<Encoder> encoders_;
    // MCU'nun kanal ve pinleri. Yalnızca yapılandırmada bir şeye bağlı olanlar bulunur
    std::map<std::uint8_t, double> pwm_;
    std::map<std::uint8_t, bool> outputs_;
    std::map<std::uint8_t, Input> inputs_;
    gz::transport::Node node_;  // inputs_'tan önce yıkılmalı: abonelikler ona yazar
    std::unique_ptr<SerialPort> serial_;
    std::unique_ptr<App> app_;
    bool warned_ = false;

    steady_clock::duration period_{};
    std::optional<steady_clock::duration> boot_time_;
    steady_clock::duration now_{};        ///< Açılıştan beri geçen simülasyon süresi
    steady_clock::duration next_step_{};
};

}  // namespace halzebo

GZ_ADD_PLUGIN(
    halzebo::System, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
