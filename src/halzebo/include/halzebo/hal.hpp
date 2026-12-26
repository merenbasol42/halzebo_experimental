/// @file hal.hpp
/// @brief MCU uygulama kodunun donanıma baktığı tek yer.
///
/// Uygulama `App<Board>` şablonudur; arkasında gerçek kart mı, Gazebo mu, yoksa bir test mi
/// olduğunu bilmez. Board, uygulamanın kullandığı aygıtları toplayan sade bir yapıdır:
///
///     struct EspBoard {
///         Esp32Hal hal;  // her kartta bulunan ortak donanım: aşağıdaki Hal
///         Mpu6050 imu;   // kullanıcının kendi aygıtı; Halzebo'nun bilmesi gerekmez
///     };
///
/// Kendi aygıtınız için tek kural, her ortamdaki karşılığının aynı işlevleri sunmasıdır.
/// Biri eksikse o ortam derlenmez. Birimleri ortak bir yapıda yazın (örnek: imu.hpp).
///
/// Ortak donanım Hal'den kendi adıyla türer (CRTP) ve kullandığı işlevlerin `_impl`
/// karşılığını yazar:
///
///     class Esp32Hal : public halzebo::Hal<Esp32Hal> {
///     public:
///         void pwm_write_impl(std::uint8_t channel, float duty) { ... }
///         ...
///     };
///
/// Hangi kartın kullanıldığı derlerken bellidir: sanal işlev, heap, RTTI ve istisna yoktur.
/// Uygulama, kartında karşılığı olmayan bir işlevi çağırırsa derlenmez.
///
/// Kanal, pin ve enkoder numaraları mantıksaldır, kartın pin adları (PA8 gibi) değildir.
/// Neye bağlı olduklarını simülasyonda halzebo.yaml, gerçek kartta türetilen sınıf (ESP32'de esp32_hal.hpp) belirler.
///
/// Uygulama sınıfı iki işlev sunar:
///   - `void init()`: açılışta bir kez.
///   - `void step()`: sabit aralıklarla (gerçek kartta zamanlayıcı). İşini bitirip dönmelidir;
///     içinde beklemek ya da sonsuz döngü kurmak simülasyonu durdurur.

#pragma once

#include <cstddef>
#include <cstdint>

namespace halzebo {

template <class Derived>
class Hal {
public:
    Hal() = default;
    Hal(const Hal&) = delete;
    Hal& operator=(const Hal&) = delete;

    /// PWM kanalının doluluk oranı: 0 (hep düşük) .. 1 (hep yüksek). Aralık dışı değer kırpılır.
    void pwm_write(std::uint8_t channel, float duty) { self().pwm_write_impl(channel, duty); }

    /// Çıkış pinini yüksek (true) ya da düşük (false) yapar.
    void gpio_write(std::uint8_t pin, bool level) { self().gpio_write_impl(pin, level); }

    /// Pinin o anki seviyesi.
    bool gpio_read(std::uint8_t pin) { return self().gpio_read_impl(pin); }

    /// Enkoderin toplam tik sayısı. int32 sınırında başa sarar; farkı uint32 ile alın.
    std::int32_t encoder_ticks(std::uint8_t encoder) { return self().encoder_ticks_impl(encoder); }

    /// Açılıştan beri geçen süre (mikrosaniye). Yaklaşık 71 dakikada bir başa sarar.
    std::uint32_t time_us() { return self().time_us_impl(); }

    /// Seri porttan, beklemeden, en çok `size` bayt okur. Okunan bayt sayısını döndürür.
    std::size_t serial_read(std::uint8_t* data, std::size_t size)
    {
        return self().serial_read_impl(data, size);
    }

    /// Seri porta, beklemeden yazar. Yazılan bayt sayısını döndürür; yer yoksa eksik olabilir.
    std::size_t serial_write(const std::uint8_t* data, std::size_t size)
    {
        return self().serial_write_impl(data, size);
    }

private:
    Derived& self() { return static_cast<Derived&>(*this); }
};

}  // namespace halzebo
