/// test_spi.cc'nin hatta taktığı iki komponent.

#include <stdexcept>

#include "halzebo/component.hpp"
#include "halzebo/spi.hpp"

namespace {

class Sensor : public halzebo::Component {
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        registers_.connect(halzebo::required<int>(sdf, "cs"));
        registers_.set(0x0F, 0xB3);
        registers_.set(0x20, {0, 0});
        registers_.set(0x30, {0, 1});
        registers_.on_write([this](std::uint8_t number, std::uint8_t) {
            if (number == 0x30) {
                registers_.set(0x20, {0, 0});
            }
        });
        registers_.on_read([this](std::uint8_t number) {
            if (number == 0x31) {
                registers_.set(number, 0);
            }
        });
    }

    /// Ölçümün iki baytı hep aynıdır: farklı okunurlarsa iki ölçüm karışmış demektir
    void update(gz::sim::EntityComponentManager&) override
    {
        ++value_;
        registers_.set(0x10, {value_, value_});
    }

    halzebo::board::SpiRegisters registers_;
    std::uint8_t value_ = 0;
};
HALZEBO_COMPONENT(Sensor)

/// Yazmacı yoktur, yalnızca mod 1'i anlar: bir önceki baytı yollar. CS yükselince konuşmanın
/// uzunluğunu saklar, sonraki konuşmaya onunla başlar. '!' gelince bozulur.
class Delay : public halzebo::Component {
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        spi_.connect(halzebo::required<int>(sdf, "cs"), {sdf.Get<int>("mode", 1).first});
        spi_.on_select([this] {
            previous_ = length_;
            length_ = 0;
        });
        spi_.on_transfer([this](std::uint8_t byte) {
            if (byte == '!') {
                throw std::runtime_error("gecikme bozuldu");
            }
            ++count_;
            const std::uint8_t answer = previous_;
            previous_ = byte;
            return answer;
        });
        spi_.on_deselect([this] {
            length_ = count_;
            count_ = 0;
        });
    }

    halzebo::board::Spi spi_;
    std::uint8_t previous_ = 0;
    std::uint8_t count_ = 0;
    std::uint8_t length_ = 0;
};
HALZEBO_COMPONENT(Delay)

}  // namespace
