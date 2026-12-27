/// test_pulses.cc'nin karta taktığı, zamanlaması ölçülen komponentler.

#include <algorithm>
#include <cstdint>

#include "halzebo/component.hpp"

namespace {

using halzebo::board::Change;
using halzebo::board::Pin;

/// Tetikten 100 us sonra <width> süren bir darbe verir, HC-SR04 gibi
class Echo : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        trig_.connect(halzebo::required<int>(sdf, "trig"));
        echo_.connect(halzebo::required<int>(sdf, "echo"));
        echo_.write(false);
        const auto width = halzebo::required<int>(sdf, "width");
        trig_.on_change([this, width](const Change& change) {
            if (!change.level()) {
                const std::uint64_t start = std::max(change.time_us + 100, free_us_);
                free_us_ = start + width + 250;
                // Bilerek ters sırada verilir
                echo_.write_at(start + width, false);
                echo_.write_at(start, true);
            }
        });
    }

private:
    Pin trig_, echo_;
    std::uint64_t free_us_ = 0;
};
HALZEBO_COMPONENT(Echo)

/// 8 bitlik kaydırma yazmacı: saat yükselince bir bit alır, bir bit verir
class ShiftRegister : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        in_.connect(halzebo::required<int>(sdf, "in"));
        out_.connect(halzebo::required<int>(sdf, "out"));
        clock_.connect(halzebo::required<int>(sdf, "clock"));
        out_.write(false);
        clock_.on_change([this](const Change& change) {
            if (change.level()) {
                out_.write((bits_ & 0x80) != 0);
                bits_ = static_cast<std::uint8_t>(bits_ << 1 | (in_.level() ? 1 : 0));
            }
        });
    }

private:
    Pin in_, out_, clock_;
    std::uint8_t bits_ = 0;
};
HALZEBO_COMPONENT(ShiftRegister)

}  // namespace
