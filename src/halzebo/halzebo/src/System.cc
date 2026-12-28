/// @file System.cc
/// @brief Halzebo'nun Gazebo giriş noktası: kart kodunu simülasyon zamanıyla çalıştırır, karta
///        takılı komponentleri her fizik adımında işletir, seri portu açar.
///
/// Bu paket robottan habersiz kalmalıdır; robota özgü eklem, topic ve pin adları buraya
/// yazılmaz, model dosyasından gelir:
///
///     <plugin filename="halzebo-system" name="halzebo::System">
///       <app>librobot.so</app>            (kart kodu: LD_LIBRARY_PATH'te aranan ad ya da yol)
///       <period_us>1000</period_us>       (step() aralığı, fizik adımının tam katı)
///       <serial>/tmp/robot-mcu</serial>   (isteğe bağlı: Edge'in açacağı seri port)
///       <component type="HalzeboL298n">...</component>   (karta takılı komponent; istenen sayıda)
///     </plugin>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

#include "App.hh"
#include "SerialPort.hh"
#include "halzebo/fields.hpp"

namespace halzebo {
using std::chrono::duration_cast;
using std::chrono::microseconds;
using std::chrono::steady_clock;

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
            app_->init();
        }
        if (now_ >= next_step_) {
            app_->step();
            next_step_ += period_;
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
        check_fields(sdf);
        model_ = model.Entity();
        const auto library = required<std::string>(sdf, "app");
        const auto period_us = required<std::int64_t>(sdf, "period_us");
        if (period_us <= 0) {
            throw std::runtime_error("<period_us> sıfırdan büyük olmalı");
        }
        period_ = microseconds(period_us);

        if (sdf.HasElement("serial")) {
            serial_ = std::make_unique<SerialPort>(sdf.Get<std::string>("serial"));
        }
        app_ = std::make_unique<App>(library, host());
        int components = 0;
        for (auto part = sdf.FindElement("component"); part;
             part = part->GetNextElement("component")) {
            if (!part->HasAttribute("type")) {
                throw std::runtime_error("<component> elemanında 'type' eksik");
            }
            app_->add_component(part->Get<std::string>("type"), part.get(), model_, &ecm);
            ++components;
        }
        app_->finish_components();

        gzmsg << "[halzebo] '" << model.Name(ecm) << "' modelinde " << library
              << " çalışıyor: " << components << " komponent, " << period_us << " us aralıkla."
              << std::endl;
    }

    /// Yazım yanlışı sessiz kalmasın. <component>'in içini komponentin kendisi okur.
    static void check_fields(const sdf::Element& sdf)
    {
        for (auto field = sdf.GetFirstElement(); field; field = field->GetNextElement()) {
            const auto& name = field->GetName();
            if (name != "app" && name != "period_us" && name != "serial" && name != "component") {
                throw std::runtime_error("<plugin> içinde bilinmeyen alan <" + name +
                                         ">. Olabilecekler: app, period_us, serial, component");
            }
        }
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

    halzebo_host_t host()
    {
        // Uygulama yalnızca PreUpdate içinde, fizik ile aynı iş parçacığında çalışır;
        // bu yüzden kilit gerekmez.
        halzebo_host_t host;
        host.context = this;
        host.period_us = static_cast<std::uint32_t>(duration_cast<microseconds>(period_).count());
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

    gz::sim::Entity model_ = gz::sim::kNullEntity;
    std::unique_ptr<SerialPort> serial_;
    std::unique_ptr<App> app_;
    bool failed_ = false;  ///< Uygulama kurulamadı ya da hata verdi, artık çağrılmaz

    steady_clock::duration period_{};
    std::optional<steady_clock::duration> boot_time_;
    steady_clock::duration now_{};        ///< Açılıştan beri geçen simülasyon süresi
    steady_clock::duration next_step_{};
};

}  // namespace halzebo

GZ_ADD_PLUGIN(
    halzebo::System, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
