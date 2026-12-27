/// @file Config.hh
/// @brief halzebo.yaml: hangi uygulama, hangi eklemde hangi motor ve enkoder,
///        motor sürücüsü, anahtarlar ve LED'ler MCU'nun hangi pinlerinde.

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "Motor.hh"

namespace halzebo {

struct MotorConfig {
    std::string joint;
    PwmDirPins driver;
    MotorSpec spec;
};

/// Enkoderin uçlarının bağlı olduğu pinler. Eklem artı yönde dönerken A, B'den önce yükselir
struct EncoderPins {
    std::uint8_t a;
    std::uint8_t b;
};

struct EncoderConfig {
    std::string joint;
    double ticks_per_rev;
    std::optional<EncoderPins> pins;  ///< Arduino ister; HAL enkodere numarasıyla erişir
};

/// Giriş pininin seviyesini simülasyonda belirleyen: bir eklemin konumu ya da bir Gazebo konusu
struct InputConfig {
    std::uint8_t pin;
    std::string topic;       ///< gz.msgs.Boolean; boşsa ekleme bakılır
    std::string joint;
    double threshold = 0.0;  ///< rad ya da m
    bool above = true;       ///< Pin, konum eşiğin üstündeyken mi (yoksa altındayken mi) yüksek
};

/// Motora bağlı olmayan çıkış pini: LED, röle... Seviyesi istenirse Gazebo'da gösterilir
struct OutputConfig {
    std::uint8_t pin;
    std::string visual;  ///< Pin yüksekken parlayan görsel; boş olabilir
    std::string topic;   ///< Seviye değiştikçe gz.msgs.Boolean yayınlanan konu; boş olabilir
};

struct Config {
    std::string app;          ///< Uygulamanın dosya adı (LD_LIBRARY_PATH'te aranır) ya da yolu
    std::int64_t period_us;   ///< Uygulamanın step() aralığı
    std::vector<MotorConfig> motors;
    std::vector<EncoderConfig> encoders;
    std::vector<InputConfig> inputs;
    std::vector<OutputConfig> outputs;
};

/// Eksik, fazla ya da geçersiz bir alanda, dosyayı ve satırı söyleyen std::runtime_error atar.
Config load_config(const std::string& path);

}  // namespace halzebo
