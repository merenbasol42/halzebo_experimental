#include "SerialPort.hh"

#include <fcntl.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <filesystem>
#include <stdexcept>

namespace fs = std::filesystem;

namespace halzebo {

SerialPort::SerialPort(const std::string& link) : link_(link)
{
    const auto fail = [&](const std::string& what) {
        const std::string reason = std::strerror(errno);
        close_all();
        throw std::runtime_error("seri port '" + link + "': " + what + ": " + reason);
    };

    mcu_ = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    char name[64];
    if (mcu_ < 0 || grantpt(mcu_) != 0 || unlockpt(mcu_) != 0 ||
        ptsname_r(mcu_, name, sizeof(name)) != 0) {
        fail("sanal terminal açılamadı");
    }
    device_ = name;
    edge_ = open(name, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    termios settings{};
    if (edge_ < 0 || tcgetattr(edge_, &settings) != 0) {
        fail("sanal terminal açılamadı");
    }
    cfmakeraw(&settings);  // yankı ve satır işleme olmasın, baytlar olduğu gibi geçsin
    if (tcsetattr(edge_, TCSANOW, &settings) != 0) {
        fail("sanal terminal ayarlanamadı");
    }

    std::error_code ignored;
    if (fs::is_symlink(link_, ignored)) {
        fs::remove(link_, ignored);  // çökmüş bir simülasyondan kalmış olabilir
    }
    if (symlink(name, link_.c_str()) != 0) {
        fail("bağ oluşturulamadı");
    }
}

SerialPort::~SerialPort()
{
    // Aynı yolu bu arada başka bir simülasyon almışsa ona dokunma
    std::error_code ignored;
    if (fs::read_symlink(link_, ignored) == device_) {
        fs::remove(link_, ignored);
    }
    close_all();
}

void SerialPort::close_all()
{
    if (edge_ >= 0) {
        close(edge_);
    }
    if (mcu_ >= 0) {
        close(mcu_);
    }
}

std::size_t SerialPort::read(std::uint8_t* data, std::size_t size)
{
    const ssize_t count = ::read(mcu_, data, size);
    return count > 0 ? static_cast<std::size_t>(count) : 0;
}

std::size_t SerialPort::write(const std::uint8_t* data, std::size_t size)
{
    // Karşıda okuyan yoksa tampon dolar ve yazılanlar düşer; MCU bunun için beklemez
    const ssize_t count = ::write(mcu_, data, size);
    return count > 0 ? static_cast<std::size_t>(count) : 0;
}

}  // namespace halzebo
