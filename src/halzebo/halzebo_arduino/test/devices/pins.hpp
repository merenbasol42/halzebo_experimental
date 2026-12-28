/// test_core.cc'nin ve test_components.cc'nin komponentlerle paylaştığı kayıt

#pragma once

#include <vector>

#include "halzebo/board.hpp"

struct Record {
    std::vector<halzebo::board::Change> steps;  ///< STEP pininin gördükleri
    std::vector<halzebo::board::Change> pwm;
    int second_reader = 0;       ///< Aynı STEP pinine takılı ikinci komponentin gördükleri
    double duty = 0.0;           ///< Son update() anında PWM pini
    std::uint64_t time_us = 0;   ///< Son update() anında kartın saati
    bool button = false;         ///< Button'ın pine vereceği seviye
    double analog = 0.0;         ///< Sensor'ün pine vereceği oran
    int ticks_to_send = 0;       ///< Enkoder sonraki update()'te bu kadar tik döner
};
