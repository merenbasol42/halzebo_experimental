/// @file bench_robot.hpp
/// @brief Motorsuz deneme için sanal tekerlekler: motor sürücüsünün göreceği PWM ve yön
///        pinlerini okur, enkoderin üreteceği A/B dalgasını enkoder pinlerine basar.
///
/// Uygulama ve Esp32Hal bunu bilmez: sinyaller gerçek pinlerden geçer, dışarıdan kablo gerekmez.

#pragma once

#include <cstdint>

#include "halzebo/imu.hpp"

namespace tamr {

class BenchRobot {
public:
    /// Kullanılacak pinlere dışarıdan bir şey bağlı mı? Boştaki pin dahili dirence uyar.
    /// Bağlı ilk GPIO'nun numarasını, hepsi boştaysa -1 döndürür. begin()'lerden önce çağrılır.
    static int find_connected_pin();

    /// Tekerlekleri döndürmeye başlar. Esp32Hal::begin()'den sonra çağrılır.
    void begin();

    /// Tekerleklerin hızına göre dönen gövdenin jiroskobu.
    halzebo::ImuSample read() const;
};

}  // namespace tamr
