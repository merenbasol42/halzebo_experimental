/// @file gazebo_main.cpp
/// @brief Test AMR'sinin MCU kodunun Gazebo girişi. Gerçek kartın girişi bunun yerine kendi
///        kartını kurar: `static EspBoard board; static test_amr::App app{board};`

#include "app.hpp"
#include "halzebo/gazebo_hal.hpp"

HALZEBO_APP(test_amr::App, halzebo::GazeboBoard)
