/// @file board.hpp
/// @brief Sanal kartın pinleri, komponent tarafından bakınca. Gazebo'yu bilmez; pini simülasyona
///        bağlayan komponenttir (component.hpp).

#pragma once

#include <cstdint>
#include <functional>
#include <type_traits>
#include <utility>

namespace halzebo::board {

struct Change {
    std::uint64_t time_us;  ///< Değiştiği an, time_us() saatiyle
    double duty;            ///< Yeni oran, 0..1; duty() ile aynı
    bool level() const { return duty >= 0.5; }
};

/// Komponentin bir ucu: configure() içinde kartın bir pinine takılır. Takılmamış uç kullanılırsa
/// std::logic_error atılır.
class Pin {
public:
    Pin() = default;
    ~Pin();
    Pin(const Pin&) = delete;
    Pin& operator=(const Pin&) = delete;

    /// Ucu kartın bu pinine takar; pin artık bağlı sayılır
    void connect(int number);
    int number() const { return number_; }  ///< Takılı değilse -1

    /// Pinin yüksek kaldığı sürenin oranı, 0..1: analogWrite(pin, 51) için 0,2, digitalWrite(pin,
    /// HIGH) için 1. Dalga üretilmez, yalnızca oranı taşınır.
    double duty() const;
    bool level() const { return duty() >= 0.5; }

    /// Her değişiklikte, sırasıyla çağrılır; bir fizik adımından kısa darbeler de kaçmaz. Kod
    /// çalışırken, değişikliğin olduğu anda çağrıldığı için Gazebo'ya erişemez: gelenleri biriktirip
    /// update() içinde kullanın. Komponentin kendi yazdıkları ona haber verilmez.
    void on_change(std::function<void(const Change&)> callback) { on_change_ = std::move(callback); }

    /// Pini kod yerine komponent sürer: sensörün çıkış ucu. İlk seviye configure() içinde
    /// yazılmalıdır; kart açıldığında pin bellidir ve pini kimin sürdüğü baştan denetlenir.
    /// Art arda yazılanlar kaybolmaz: her biri kodun kesme işlevine ayrı ayrı ulaşır.
    void write(bool level);

    /// write() gibi, ama seviye kartın saati `time_us` olunca değişir. Bir fizik adımından kısa ya da
    /// süresi ölçülecek darbeler içindir (HC-SR04'ün yankısı): on_change() içinde, gelen
    /// Change::time_us'nin üstüne ekleyerek verin. Geçmiş bir an, hemen demektir. Bekleyenler
    /// zaman sırasıyla olur, araya giren write() onları silmez.
    void write_at(std::uint64_t time_us, bool level);

    /// Analog çıkışlı sensör: pindeki gerilimin, kartın ölçebildiği en yüksek gerilime oranı, 0..1.
    /// Kod onu analogRead ile okur. Aralığın dışı, gerçek çeviricideki gibi uçta kalır. digitalRead
    /// ve kesmeler için 0,5'ten itibaren yüksektir. İlk değer yine configure() içinde yazılır.
    void write_analog(double ratio);

    /// write(0.3) sessizce "yüksek" olmasın diye derlenmez; write_analog kullanın
    template <typename T, typename = std::enable_if_t<std::is_floating_point_v<T>>>
    void write(T ratio) = delete;

private:
    friend void set(std::uint8_t number, double duty);

    std::uint8_t connected_number() const;
    void become_writer();

    int number_ = -1;
    std::function<void(const Change&)> on_change_;
};

/// Kartın saati: açılıştan beri geçen simülasyon süresi. millis() ile aynı saattir ama okumak süre
/// almaz. Kod period_us kadar önden koşar, bu yüzden Change::time_us bundan ileride olabilir.
std::uint64_t time_us();

}  // namespace halzebo::board
