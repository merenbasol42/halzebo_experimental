/// @file fields.hpp
/// @brief Model dosyasındaki alanları okumak için. Eklenti <plugin>'in, komponentler <component>'in
///        alanlarını bununla okur.

#pragma once

#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>

#include <sdf/Element.hh>

namespace halzebo {

/// Yazılması zorunlu alan. sdf.Get eksik alanda ve "7x" gibi bir sayıda sessizce bir değer uydurur;
/// bu, hata verir. İsteğe bağlı alan için: sdf.Get<double>("ad", varsayılan).first
template <typename T>
T required(const sdf::Element& sdf, const std::string& name)
{
    const auto element = sdf.FindElement(name);
    if (!element) {
        throw std::runtime_error("<" + name + "> eksik");
    }
    const auto text = element->GetValue();
    T value{};
    bool valid = false;
    if (text) {
        if constexpr (std::is_arithmetic_v<T> && !std::is_same_v<T, bool>) {
            std::istringstream stream(text->GetAsString());
            stream.imbue(std::locale::classic());
            if (std::is_integral_v<T> && stream.str().find("0x") != std::string::npos) {
                stream >> std::hex;  // I2C adresleri: 0x68
            }
            valid = (stream >> value) && (stream >> std::ws).eof();
        } else {
            valid = text->template Get<T>(value);
        }
    }
    if (!valid) {
        throw std::runtime_error(
            "<" + name + "> okunamadı: '" + (text ? text->GetAsString() : "") + "'");
    }
    return value;
}

/// Yazılması zorunlu, sıfırdan büyük olması gereken alan: tork, hız, çözünürlük...
inline double required_positive(const sdf::Element& sdf, const std::string& name)
{
    const auto value = required<double>(sdf, name);
    if (!(value > 0.0)) {
        throw std::runtime_error("<" + name + "> sıfırdan büyük olmalı");
    }
    return value;
}

}  // namespace halzebo
