/// @file Config.hh
/// @brief halzebo.yaml: hangi kart kodu, hangi aralıkla çalışacak. Karta takılı komponentler model
///        dosyasındaki <component> elemanlarındadır.

#pragma once

#include <cstdint>
#include <string>

namespace halzebo {

struct Config {
    std::string app;         ///< Kart kodunun dosya adı (LD_LIBRARY_PATH'te aranır) ya da yolu
    std::int64_t period_us;  ///< step() aralığı
};

/// Eksik, fazla ya da geçersiz bir alanda, dosyayı ve satırı söyleyen std::runtime_error atar.
Config load_config(const std::string& path);

}  // namespace halzebo
