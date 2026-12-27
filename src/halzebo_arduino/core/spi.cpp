#include "SPI.h"

#include <cstdio>
#include <cstring>

namespace {

class EmptySpi final : public HardwareSPI {
public:
    uint8_t transfer(uint8_t byte) override
    {
        transfer(&byte, 1);
        return byte;
    }
    uint16_t transfer16(uint16_t data) override
    {
        transfer(&data, sizeof(data));
        return data;
    }
    void transfer(void* data, size_t size) override
    {
        if (!reported_) {
            reported_ = true;
            std::fputs("[halzebo] SPI: simülasyonda bu hatta aygıt takılamaz; okunan her bayt "
                       "0xFF'tir.\n", stderr);
        }
        std::memset(data, 0xFF, size);
        yield();
    }

    void usingInterrupt(int) override {}
    void notUsingInterrupt(int) override {}
    void beginTransaction(SPISettings) override {}
    void endTransaction() override {}
    void attachInterrupt() override {}
    void detachInterrupt() override {}
    void begin() override {}
    void end() override {}

private:
    bool reported_ = false;
};

EmptySpi spi;

}  // namespace

HardwareSPI& SPI = spi;
