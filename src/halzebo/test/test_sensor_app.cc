/// Kullanıcının kendi sensörünü eklediği uygulama: IMU ile tekerleği 10 rad/s'de tutar,
/// 1 numaralı pin yükselince frenler.

#include "halzebo/gazebo_hal.hpp"
#include "halzebo/gazebo_imu.hpp"

namespace {

template <class Board>
class SensorApp {
public:
    explicit SensorApp(Board& board) : board_(board) {}

    void init() { board_.hal.gpio_write(0, true); }

    void step()
    {
        const bool slow = board_.imu.read().angular_velocity.z < 10.0f;
        board_.hal.pwm_write(0, slow && !board_.hal.gpio_read(1) ? 1.0f : 0.0f);
    }

private:
    Board& board_;
};

struct SensorBoard : halzebo::GazeboBoard {
    using GazeboBoard::GazeboBoard;
    halzebo::GazeboImu imu{"wheel"};

    void update(gz::sim::EntityComponentManager& ecm, const gz::sim::Model& model)
    {
        imu.update(ecm, model);
    }
};

}  // namespace

HALZEBO_APP(SensorApp, SensorBoard)
