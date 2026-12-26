/// Testlerin MCU uygulaması: ilk 300 ms motoru tam gerilimle sürer, sonra frenler.
/// Seri porttan geleni geri yollar.

#include "halzebo/gazebo_hal.hpp"

namespace {

template <class Board>
class TestApp {
public:
    explicit TestApp(Board& board) : board_(board) {}

    void init()
    {
        board_.hal.gpio_write(0, true);
        board_.hal.pwm_write(0, 0.0f);
    }

    void step()
    {
        board_.hal.pwm_write(0, board_.hal.time_us() < 300000u ? 1.0f : 0.0f);

        std::uint8_t data[16];
        board_.hal.serial_write(data, board_.hal.serial_read(data, sizeof(data)));
    }

private:
    Board& board_;
};

}  // namespace

HALZEBO_APP(TestApp, halzebo::GazeboBoard)
