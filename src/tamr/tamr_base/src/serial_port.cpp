#include "tamr_base/serial_port.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>

namespace tamr_base {

bool SerialPort::open()
{
    close();
    fd_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    termios settings{};
    if (fd_ < 0 || tcgetattr(fd_, &settings) != 0) {
        close();
        return false;
    }
    cfmakeraw(&settings);  // 8N1; yankı ve satır işleme yok
    settings.c_cflag |= CLOCAL | CREAD;
    cfsetspeed(&settings, B115200);
    if (tcsetattr(fd_, TCSANOW, &settings) != 0) {
        close();
        return false;
    }
    tcflush(fd_, TCIFLUSH);  // biz yokken birikmiş eski iletiler
    return true;
}

void SerialPort::close()
{
    if (fd_ >= 0) {
        ::close(fd_);
    }
    fd_ = -1;
}

std::size_t SerialPort::read(std::uint8_t* data, std::size_t size)
{
    if (!is_open()) {
        return 0;
    }
    const ssize_t count = ::read(fd_, data, size);
    if (count > 0) {
        return static_cast<std::size_t>(count);
    }
    // Ham kipte (VMIN=1) boş port EAGAIN verir; 0, karşı ucun kapandığını gösterir
    if (count == 0 || (errno != EAGAIN && errno != EINTR)) {
        close();
    }
    return 0;
}

bool SerialPort::write(const std::uint8_t* data, std::size_t size)
{
    return is_open() && ::write(fd_, data, size) == static_cast<ssize_t>(size);
}

}  // namespace tamr_base
