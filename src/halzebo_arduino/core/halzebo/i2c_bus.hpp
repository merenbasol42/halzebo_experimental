/// @file i2c_bus.hpp
/// @brief Wire ile aygıtlar arasındaki bağlantı. Aygıt yazanlar i2c_device.hpp'yi kullanır; bu
///        dosya, aygıtı olmayan sketch'ler Gazebo'ya bağlanmasın diye ayrıdır.

#pragma once

#include <cstddef>
#include <cstdint>

namespace halzebo {

class I2cPort {
public:
    virtual ~I2cPort() = default;

    /// Sketch'in yolladığı baytlar; adres yoklanırken `size` sıfırdır. Kabul edilmezse false.
    virtual bool write(const std::uint8_t* data, std::size_t size) = 0;

    /// Sketch'in istediği baytlar. `size` baytın tamamı doldurulmalıdır.
    virtual void read(std::uint8_t* data, std::size_t size) = 0;

    virtual void update_from(void* ecm, std::uint64_t model) = 0;

    std::uint8_t address = 0;  ///< Takılı olduğu adres
};

/// Aygıtı hatta takar. Genel nesneler kurulurken çağrılır; adres hatasını check_i2c bildirir.
void connect_i2c(int address, I2cPort& device);

/// Yanlış ya da çakışan adres varsa std::runtime_error atar
void check_i2c();
void update_i2c(void* ecm, std::uint64_t model);

}  // namespace halzebo
