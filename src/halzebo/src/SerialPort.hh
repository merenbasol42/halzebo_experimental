/// @file SerialPort.hh
/// @brief MCU'nun seri portu: Edge tarafının gerçek bir cihaz gibi açabildiği sanal terminal.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace halzebo {

class SerialPort {
public:
    /// `link`: Edge tarafının açacağı yol. Açılan /dev/pts/N aygıtına sembolik bağdır.
    explicit SerialPort(const std::string& link);
    ~SerialPort();
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    std::size_t read(std::uint8_t* data, std::size_t size);
    std::size_t write(const std::uint8_t* data, std::size_t size);

private:
    void close_all();

    std::string link_;
    std::string device_;
    int mcu_ = -1;   ///< MCU'nun ucu
    int edge_ = -1;  ///< Edge'in ucu; kimse bağlı değilken de port var olsun diye açık durur
};

}  // namespace halzebo
