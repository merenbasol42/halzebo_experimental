/// Buton: pinin seviyesini bir Gazebo konusundan siz belirlersiniz. Açılışta düşüktür.
///
///     <component type="HalzeboButton"> <pin>5</pin> <topic>/button</topic> </component>
///
///     gz topic -t /button -m gz.msgs.Boolean -p 'data: true'

#include <atomic>
#include <functional>
#include <stdexcept>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/transport/Node.hh>

#include "halzebo/component.hpp"

namespace {

class HalzeboButton : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        pin_.connect(halzebo::required<int>(sdf, "pin"));
        pin_.write(false);
        const auto topic = halzebo::required<std::string>(sdf, "topic");
        const std::function<void(const gz::msgs::Boolean&)> receive =
            [this](const gz::msgs::Boolean& message) { received_ = message.data(); };
        if (!node_.Subscribe(topic, receive)) {
            throw std::runtime_error("'" + topic + "' konusu dinlenemedi");
        }
    }

    void update(gz::sim::EntityComponentManager&) override { pin_.write(received_); }

private:
    halzebo::board::Pin pin_;
    std::atomic<bool> received_{false};  ///< Başka iş parçacığı yazar; pine yalnızca update() yazar
    gz::transport::Node node_;           ///< Sonda durur ki önce yıkılsın: abonelik received_'a yazar
};
HALZEBO_COMPONENT(HalzeboButton)

}  // namespace
