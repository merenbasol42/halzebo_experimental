/// @file gazebo_main.cpp
/// @brief Uygulamanın Gazebo girişi. Gerçek kartınki: esp32/src/main.cpp

#include "app.hpp"
#include "halzebo/gazebo_hal.hpp"

HALZEBO_APP(App, halzebo::GazeboBoard)
