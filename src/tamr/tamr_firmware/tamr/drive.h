/// @file drive.h
/// @brief Sürüş denetleyicisi: hız komutunu tekerlek hızlarına çevirir, iki tekeri PI ile sürer.
///
/// Donanıma dokunmaz: ölçümleri alır, motorlara verilecek duty'yi hesaplar. Pinler tamr.ino'dadır.

#pragma once

#include <stdint.h>

#include "robot.h"

class Drive {
public:
    struct Wheel {
        int32_t ticks;
        float speed;     // ölçülen, rad/s
        float target;    // istenen, rad/s
        float integral;  // duty
        float duty;      // motora verilecek: -1 (tam geri) .. 1 (tam ileri), 0'da motor frenler
    };

    /// Açılışta bir kez, robot dururken.
    void begin(uint32_t now_us, int32_t left_ticks, int32_t right_ticks);

    /// Bilgisayarın istediği hız: m/s ve rad/s. COMMAND_TIMEOUT_US içinde yinelenmelidir.
    void command(uint32_t now_us, float linear, float angular);

    /// Düzenli aralıklarla çağrılır; iki çağrının arası now_us'den ölçülür.
    void update(uint32_t now_us, int32_t left_ticks, int32_t right_ticks, bool estop);

    const Wheel& wheel(int id) const { return wheels_[id]; }
    uint32_t time_us() const { return time_us_; }  ///< Son update()'inki
    bool estop() const { return estop_; }
    bool command_timeout() const { return command_timeout_; }

private:
    struct Velocity {
        float linear;
        float angular;
    };

    void update_target(float dt);
    void drive(float dt);
    void drive_wheel(Wheel& wheel, float target, float dt);
    void stop_immediately();

    Wheel wheels_[2] = {};
    Velocity command_ = {};  // bilgisayarın son istediği
    Velocity target_ = {};   // ivme sınırlarıyla ona yaklaşan hedef
    uint32_t time_us_ = 0;
    uint32_t command_time_us_ = 0;
    bool command_timeout_ = false;
    bool estop_ = false;
};
