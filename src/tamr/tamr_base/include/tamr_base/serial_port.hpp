/// @file serial_port.hpp
/// @brief MCU'nun bağlı olduğu seri port (termios, ham kip, beklemesiz).

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace tamr_base {

class SerialPort {
public:
    explicit SerialPort(std::string path) : path_(std::move(path)) {}
    ~SerialPort() { close(); }
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    /// Aygıt yoksa (kablo takılı değil, Gazebo açılmadı) false döner; yeniden denenebilir.
    bool open();
    void close();
    bool is_open() const { return fd_ >= 0; }
    const std::string& path() const { return path_; }

    /// Bekleyen baytları okur ve sayısını döndürür, yoksa 0. Bağlantı koptuysa portu kapatır.
    std::size_t read(std::uint8_t* data, std::size_t size);

    /// Baytların hepsi yazılamadıysa false.
    bool write(const std::uint8_t* data, std::size_t size);

private:
    std::string path_;
    int fd_ = -1;
};

}  // namespace tamr_base
