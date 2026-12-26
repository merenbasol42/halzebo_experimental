/// @file gazebo_main.cpp
/// @brief MCU kodunun Gazebo girişi. Gerçek kartın girişi bunun yerine kendi kartını kurar:
///        `static EspBoard board; static tamr::App app{board};`

#include "app.hpp"
#include "halzebo/gazebo_hal.hpp"
#include "halzebo/gazebo_imu.hpp"

namespace {

struct GazeboBoard : halzebo::GazeboBoard {
    using halzebo::GazeboBoard::GazeboBoard;

    // Gazebo sabit eklemli gövdeleri kök gövdede birleştirir, imu_link ayrı durmaz. IMU
    // robotun dönme ekseninde ve gövdeyle aynı yönde olduğundan ölçüm yine de aynıdır.
    halzebo::GazeboImu imu{"base_footprint"};

    void update(gz::sim::EntityComponentManager& ecm, const gz::sim::Model& model)
    {
        imu.update(ecm, model);
    }
};

}  // namespace

HALZEBO_APP(tamr::App, GazeboBoard)
