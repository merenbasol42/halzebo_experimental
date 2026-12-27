/// @file spi.hpp
/// @brief Komponentin SPI ucu. board::Pin gibi komponentin içine konur, configure() içinde takılır.
///
/// SPI'da adres yoktur: her komponentin bir seçme pini (CS) vardır ve yalnızca kod o pini LOW
/// yapınca dinler. Her baytta iki yön birden işler: kod bir bayt yollarken bir bayt da alır.
///
///     registers_.connect(halzebo::required<int>(sdf, "cs"));   // SpiRegisters
///
///     <component type="..."> <cs>10</cs> </component>
///
/// Yazmaç düzenine uymayan çipler Spi'yi kullanır, baytları kendisi işler.

#pragma once

#include <cstdint>
#include <functional>
#include <initializer_list>
#include <utility>

#include "halzebo/board.hpp"
#include "halzebo/registers.hpp"

namespace halzebo::board {

class Spi {
public:
    Spi() = default;
    ~Spi();
    Spi(const Spi&) = delete;
    Spi& operator=(const Spi&) = delete;

    /// Seçme pinini takar. Kod ona dokunana kadar pin yüksektir (modüllerdeki direnç gibi).
    /// `modes`: çipin anladığı SPI modları; kod başka bir modla konuşursa uyarılır ve 0xFF okur.
    void connect(int cs, std::initializer_list<int> modes = {0, 3});
    int cs() const { return cs_.number(); }  ///< Takılı değilse -1

    /// Kod bir bayt yollayınca çağrılır; dönen bayt, kodun aynı anda aldığıdır. Yanıt bu bayta
    /// değil öncekilere bağlı olabilir: bu bayt gelirken çip kendininkini zaten yolluyordur.
    void on_transfer(std::function<std::uint8_t(std::uint8_t byte)> callback)
    {
        on_transfer_ = std::move(callback);
    }
    /// CS düşünce: yeni bir konuşma başlıyor
    void on_select(std::function<void()> callback) { on_select_ = std::move(callback); }
    /// CS yükselince: konuşma bitti. Bazı çipler geleni ancak şimdi uygular (74HC595).
    void on_deselect(std::function<void()> callback) { on_deselect_ = std::move(callback); }

    // SPI'nin çağırdıkları
    bool selected() const { return !cs_.level(); }
    bool understands(int mode) const { return modes_ >> mode & 1; }
    std::uint8_t transfer(std::uint8_t byte);

private:
    Pin cs_;
    unsigned modes_ = 0;  ///< n. bit: n. modu anlar
    std::function<std::uint8_t(std::uint8_t)> on_transfer_;
    std::function<void()> on_select_;
    std::function<void()> on_deselect_;
};

/// SPI'dan okunup yazılan yazmaçlar, sensörlerin çoğundaki düzenle: CS düştükten sonraki ilk
/// baytın üst biti 1 ise okuma, 0 ise yazma; kalan 7 bit yazmacın numarasıdır. Sonraki baytlar
/// oradan sırayla ilerler.
///
/// Okunan değerler CS'in düştüğü andakilerdir: konuşma sürerken update() yeni ölçüm yazsa da
/// kod bir ölçümün yüksek baytını ötekinin düşük baytıyla karıştırmaz.
class SpiRegisters : public Registers {
public:
    SpiRegisters();
    void connect(int cs, std::initializer_list<int> modes = {0, 3});

private:
    std::uint8_t transfer(std::uint8_t byte);

    Values selected_values_{};
    bool addressed_ = false;  ///< Yazmacı seçen ilk bayt geldi
    bool reading_ = false;
    std::uint8_t next_ = 0;
    Spi spi_;
};

}  // namespace halzebo::board
