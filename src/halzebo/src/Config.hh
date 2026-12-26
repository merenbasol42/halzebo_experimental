/// @file Config.hh
/// @brief halzebo.yaml: hangi uygulama, hangi eklemde hangi motor ve enkoder.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "Motor.hh"

namespace halzebo {

struct MotorConfig {
    std::string joint;
    MotorSpec spec;
};

struct EncoderConfig {
    std::string joint;
    double ticks_per_rev;
};

struct Config {
    std::string app;          ///< Uygulamanın dosya adı (LD_LIBRARY_PATH'te aranır) ya da yolu
    std::int64_t period_us;   ///< app_step aralığı
    std::vector<MotorConfig> motors;
    std::vector<EncoderConfig> encoders;
};

/// Eksik, fazla ya da geçersiz bir alanda, dosyayı ve satırı söyleyen std::runtime_error atar.
Config load_config(const std::string& path);

}  // namespace halzebo
