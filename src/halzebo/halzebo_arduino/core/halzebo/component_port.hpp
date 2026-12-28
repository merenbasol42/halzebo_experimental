/// @file component_port.hpp
/// @brief Arduino işlevleri (core.cpp) ile komponentler arasındaki bağlantı. Komponent yazanlar
///        component.hpp'yi kullanır; bu dosya, komponenti olmayan sketch'ler Gazebo'ya bağlanmasın
///        diye ayrıdır.

#pragma once

#include <cstdint>
#include <exception>
#include <memory>

namespace halzebo {

class ComponentPort {
public:
    ComponentPort() = default;
    virtual ~ComponentPort() = default;
    ComponentPort(const ComponentPort&) = delete;
    ComponentPort& operator=(const ComponentPort&) = delete;

    /// `sdf`: model dosyasındaki <component>, sdf::Element
    virtual void configure_from(const void* sdf, std::uint64_t model, void* ecm) = 0;
    virtual void update_from(void* ecm) = 0;
};

/// Model dosyasında `type` olarak yazılabilecek bir ad ekler. Genel nesneler kurulurken çağrılır.
void register_component(const char* type, std::unique_ptr<ComponentPort> (*create)());

/// Bu türden bir komponent kurar ve ayarlar. Tür yoksa ya da ayarlanamıyorsa nedenini söyleyen
/// std::runtime_error atar.
void add_component(const char* type, const void* sdf, std::uint64_t model, void* ecm);

/// Bütün komponentler eklenince çağrılır; bundan sonra pin takılamaz
void finish_components();
/// Pinleri ve hatları takma zamanı geçti mi?
bool components_finished();
void update_components(void* ecm);

/// Sonraki update_components()'te atılacak istisna; ilki saklanır
void keep_error(std::exception_ptr error);

/// Komponentin, kod çalışırken çağrılan işlevi için: orası kodun yığınıdır, istisna oradan
/// eklentiye geçemez, saklanır.
template <typename Call>
void guarded(const Call& call)
{
    try {
        call();
    } catch (...) {
        keep_error(std::current_exception());
    }
}

namespace board {

bool connected(std::uint8_t pin);  ///< Pini kullanan bir komponent var
bool driven(std::uint8_t pin);     ///< Pine yazan bir komponent var
bool level(std::uint8_t pin);      ///< Pinin şu anki seviyesi

/// Pinde ölçülecek gerilim, 0..1. Kodun sürdüğü pinde PWM'in ortalaması değil, o anki seviyedir.
double voltage(std::uint8_t pin);

/// Pinin yeni oranı; değiştiyse komponentlere haber verir
void set(std::uint8_t pin, double duty);

/// Komponentlerin son çağrıdan beri yazdığı kenarları sırasıyla verir. O sırada yazılanlar sonraki
/// çağrıya kalır.
void deliver(void (*edge)(std::uint8_t pin, bool level));

/// Pin::write_at ile verilenlerden en yakınının zamanı; yoksa UINT64_MAX
std::uint64_t next_timed();
/// O en yakın olanı pine yazar
void apply_next_timed();

}  // namespace board

/// Kartın kendi ürettiği darbeler (tone, Servo): kod başka iş yaparken de sürer. Pin her
/// `period_us`'de bir, `high_us` boyunca yüksek kalır. Pin zaten darbe üretiyorsa yeni değerler
/// sonraki darbede geçerli olur. `function`: uyarıda yazılacak ad.
void start_pulses(std::uint8_t pin, double period_us, double high_us, const char* function);
/// Süren darbe tamamlanır, yenisi başlamaz: servo yarım darbeyi başka bir açı sanmasın
void finish_pulses(std::uint8_t pin);
}  // namespace halzebo
