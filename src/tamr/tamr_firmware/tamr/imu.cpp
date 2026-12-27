#include "imu.h"

#include <Arduino.h>
#include <Wire.h>

// Yazmaçlar: MPU-6000/MPU-6050 Register Map and Descriptions, RM-MPU-6000A
namespace {

constexpr uint8_t kAddress = 0x68;  // AD0 ucu boşta ya da toprakta
constexpr float kGyroScale = PI / 180.0f / 65.5f;    // ±500 derece/s aralığında
constexpr float kAccelScale = 9.80665f / 8192.0f;  // ±4 g aralığında

bool writeRegister(uint8_t number, uint8_t value)
{
    Wire.beginTransmission(kAddress);
    Wire.write(number);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

int16_t readInt16()
{
    const int high = Wire.read();
    const int low = Wire.read();
    return static_cast<int16_t>(high << 8 | low);
}

}  // namespace

bool imuBegin()
{
    Wire.begin();
    Wire.setClock(400000);
    return writeRegister(0x6B, 0x01)      // uyan; saat kaynağı jiroskop
           && writeRegister(0x1A, 3)      // 44 Hz alçak geçiren süzgeç: 50 Hz'de okunuyor
           && writeRegister(0x1B, 0x08)   // jiroskop ±500 derece/s; robot en çok 380 ile döner
           && writeRegister(0x1C, 0x08);  // ivmeölçer ±4 g
}

bool imuRead(ImuSample& sample)
{
    constexpr uint8_t kSize = 14;  // ivme, sıcaklık, jiroskop: 7 sayı
    Wire.beginTransmission(kAddress);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(kAddress, kSize) != kSize) {
        return false;
    }
    for (float& acceleration : sample.acceleration) {
        acceleration = readInt16() * kAccelScale;
    }
    readInt16();
    for (float& rate : sample.angular_velocity) {
        rate = readInt16() * kGyroScale;
    }
    return true;
}
