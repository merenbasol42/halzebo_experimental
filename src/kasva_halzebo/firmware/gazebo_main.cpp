/// @file gazebo_main.cpp
/// @brief Kasva'nın MCU kodunun Gazebo girişi. Gerçek kartın girişi bunun yerine kendi
///        kartını kurar: `static EspBoard board; static kasva::App app{board};`

#include "app.hpp"
#include "halzebo/gazebo_hal.hpp"

HALZEBO_APP(kasva::App, halzebo::GazeboBoard)
