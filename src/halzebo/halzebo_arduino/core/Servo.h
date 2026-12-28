/// @file Servo.h
/// @brief Hobi servosu. Arduino'nun Servo kitaplığıyla aynı işlevler; Gazebo'da onun yerine bu
///        derlenir. Pinde gerçek kitaplıktaki gibi 20 ms'de bir darbe vardır, açıyı darbenin eni
///        belirler: 544 us 0 derece, 2400 us 180 derecedir.

#pragma once

#include <Arduino.h>

#define MIN_PULSE_WIDTH 544
#define MAX_PULSE_WIDTH 2400
#define DEFAULT_PULSE_WIDTH 1500
#define REFRESH_INTERVAL 20000

class Servo {
public:
    Servo();
    /// Servonun sıra numarasını döndürür. min ve max: 0 ve 180 derecenin darbeleri, us
    uint8_t attach(int pin, int min = MIN_PULSE_WIDTH, int max = MAX_PULSE_WIDTH);
    void detach();  ///< Darbeler kesilir, servo boşta kalır
    /// 0..180 derece; 544 ve üstü mikrosaniye sayılır
    void write(int value);
    void writeMicroseconds(int us);
    int read() const;  ///< Son yazılan açı; servonun gerçekte nerede olduğu bilinmez
    int readMicroseconds() const { return pulse_us_; }
    bool attached() const { return pin_ != -1; }

private:
    void send() const;

    uint8_t index_;
    int pin_ = -1;
    int min_us_ = MIN_PULSE_WIDTH;
    int max_us_ = MAX_PULSE_WIDTH;
    int pulse_us_ = DEFAULT_PULSE_WIDTH;
};
