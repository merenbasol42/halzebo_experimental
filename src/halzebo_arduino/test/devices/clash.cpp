#include "halzebo/i2c_device.hpp"

namespace {

struct Chip : halzebo::I2cRegisters {};

halzebo::I2cConnection<Chip> first{0x50};
halzebo::I2cConnection<Chip> second{0x50};

}  // namespace
