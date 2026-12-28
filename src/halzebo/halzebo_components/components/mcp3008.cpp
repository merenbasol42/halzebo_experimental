/// Simüle MCP3008: SPI'dan okunan, 10 bitlik, sekiz kanallı analog çevirici. Bir kanalında, eklemle
/// birlikte dönen bir potansiyometre vardır; öbür kanallar 0 okur. Yazmacı
/// olmayan kendi SPI çipiniz için kopyalayıp sınıfın adını değiştirin.
///
///     <component type="HalzeboMcp3008">
///       <cs>10</cs>
///       <channel>0</channel>
///       <joint>arm_joint</joint>
///       <min>-2.36</min>    <!-- potansiyometrenin 0 okuduğu açı, rad -->
///       <max>2.36</max>     <!-- 1023 okuduğu açı -->
///     </component>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include <gz/sim/Joint.hh>

#include "halzebo/component.hpp"
#include "halzebo/spi.hpp"

namespace {

class HalzeboMcp3008 : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        spi_.connect(halzebo::required<int>(sdf, "cs"));  // Mod 0 ve 3'ü anlar
        spi_.on_select([this] { received_ = 0; });
        spi_.on_transfer([this](std::uint8_t byte) { return transfer(byte); });
        channel_ = halzebo::required<int>(sdf, "channel");
        if (channel_ < 0 || channel_ > 7) {
            throw std::runtime_error("<channel> 0 ile 7 arasında olmalı");
        }
        min_ = halzebo::required<double>(sdf, "min");
        max_ = halzebo::required<double>(sdf, "max");
        if (!(min_ < max_)) {
            throw std::runtime_error("<min>, <max>'tan küçük olmalı");
        }
        joint_ = halzebo::required_joint(sdf, model, ecm);
        joint_.EnablePositionCheck(ecm);
        measure(0.0);  // Gazebo konumu ilk fizik adımında hesaplar, o ana dek 0 sayılır
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto position = joint_.Position(ecm);
        if (position && !position->empty()) {
            measure((*position)[0]);
        }
    }

private:
    void measure(double angle)
    {
        const double ratio = std::clamp((angle - min_) / (max_ - min_), 0.0, 1.0);
        value_ = static_cast<int>(std::lround(ratio * 1023));
    }

    /// Veri sayfasındaki üç baytlık konuşma. Kod yollar: 00000001 | 1 kanal(3) xxxx | xxxxxxxx.
    /// Çip yanıtlar: boş | xxxxx0 ve ölçümün üst 2 biti | alt 8 biti
    std::uint8_t transfer(std::uint8_t byte)
    {
        switch (received_++) {
        case 0:
            started_ = byte == 0x01;
            return 0xFF;
        case 1:
            // Üst bit 0 ise iki kanalın farkı istenir; bu komponentte yok
            answer_ = started_ && (byte & 0x80) && (byte >> 4 & 7) == channel_ ? value_ : 0;
            return static_cast<std::uint8_t>(0xF8 | answer_ >> 8);
        case 2:
            return static_cast<std::uint8_t>(answer_);
        default:
            return 0;
        }
    }

    halzebo::board::Spi spi_;
    gz::sim::Joint joint_;
    int channel_ = 0;
    double min_ = 0.0;
    double max_ = 0.0;
    int value_ = 0;    ///< Potansiyometrenin şu anki değeri, 0..1023
    int answer_ = 0;   ///< Süren konuşmada yollanan
    int received_ = 0;
    bool started_ = false;
};
HALZEBO_COMPONENT(HalzeboMcp3008)

}  // namespace
