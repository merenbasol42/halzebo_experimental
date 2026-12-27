#include "Config.hh"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <set>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace halzebo {
namespace {

[[noreturn]] void fail(const YAML::Node& node, const std::string& message)
{
    // Boş dosyada satır bilgisi yoktur (-1)
    const int line = std::max(node.Mark().line, 0) + 1;
    throw std::runtime_error("satır " + std::to_string(line) + ": " + message);
}

void check_keys(const YAML::Node& node, std::initializer_list<const char*> allowed)
{
    if (!node.IsMap()) {
        fail(node, "'alan: değer' satırları bekleniyordu");
    }
    for (const auto& item : node) {
        const auto key = item.first.as<std::string>();
        if (std::find(allowed.begin(), allowed.end(), key) == allowed.end()) {
            fail(item.first, "bilinmeyen alan '" + key + "'");
        }
    }
}

template <typename T>
T read(const YAML::Node& node, const std::string& key)
{
    const YAML::Node value = node[key];
    if (!value) {
        fail(node, "'" + key + "' eksik");
    }
    try {
        return value.as<T>();
    } catch (const YAML::BadConversion&) {
        fail(value, "'" + key + "' okunamadı");
    }
}

double read_positive(const YAML::Node& node, const std::string& key)
{
    const auto value = read<double>(node, key);
    if (!std::isfinite(value) || value <= 0.0) {
        fail(node[key], "'" + key + "' sıfırdan büyük olmalı");
    }
    return value;
}

YAML::Node read_list(const YAML::Node& root, const std::string& key)
{
    const YAML::Node list = root[key];
    if (list && !list.IsSequence()) {
        fail(list, "'" + key + "' bir liste olmalı");
    }
    return list;
}

/// Kanal ya da pin numarası. `used` öncekileri tutar: aynısı iki yerde
/// kullanılıyorsa neredeyse kesin kopyala-yapıştır hatasıdır.
std::uint8_t read_pin(const YAML::Node& node, const std::string& key, std::set<int>& used)
{
    const int pin = read<int>(node, key);
    if (pin < 0 || pin > 255) {
        fail(node[key], "'" + key + "' 0 ile 255 arasında olmalı");
    }
    if (!used.insert(pin).second) {
        fail(node[key], "'" + key + ": " + std::to_string(pin) + "' zaten kullanılıyor");
    }
    return static_cast<std::uint8_t>(pin);
}

EncoderConfig read_encoder(const YAML::Node& node, std::set<int>& pins)
{
    check_keys(node, {"joint", "ticks_per_rev", "a", "b"});
    EncoderConfig encoder{read<std::string>(node, "joint"), read_positive(node, "ticks_per_rev"),
                          std::nullopt};
    if (node["a"] || node["b"]) {
        const std::uint8_t a = read_pin(node, "a", pins);
        encoder.pins = EncoderPins{a, read_pin(node, "b", pins)};
    }
    return encoder;
}

InputConfig read_input(const YAML::Node& node, std::set<int>& pins)
{
    check_keys(node, {"pin", "joint", "above", "below", "topic"});
    InputConfig input;
    input.pin = read_pin(node, "pin", pins);
    if (node["topic"]) {
        if (node["joint"] || node["above"] || node["below"]) {
            fail(node, "'topic' varken 'joint', 'above' ve 'below' yazılamaz");
        }
        input.topic = read<std::string>(node, "topic");
        return input;
    }
    input.joint = read<std::string>(node, "joint");
    input.above = static_cast<bool>(node["above"]);
    if (input.above == static_cast<bool>(node["below"])) {
        fail(node, "'above' ve 'below' alanlarından tam olarak biri yazılmalı");
    }
    const std::string key = input.above ? "above" : "below";
    input.threshold = read<double>(node, key);
    if (!std::isfinite(input.threshold)) {
        fail(node[key], "'" + key + "' sonlu bir sayı olmalı");
    }
    return input;
}

OutputConfig read_output(const YAML::Node& node, std::set<int>& pins)
{
    check_keys(node, {"pin", "visual", "topic"});
    OutputConfig output;
    output.pin = read_pin(node, "pin", pins);
    if (node["visual"]) {
        output.visual = read<std::string>(node, "visual");
    }
    if (node["topic"]) {
        output.topic = read<std::string>(node, "topic");
    }
    return output;
}

Config parse(const YAML::Node& root)
{
    check_keys(root, {"app", "period_us", "motors", "encoders", "inputs", "outputs"});
    Config config;
    config.app = read<std::string>(root, "app");
    config.period_us = read<std::int64_t>(root, "period_us");
    if (config.period_us <= 0) {
        fail(root["period_us"], "'period_us' sıfırdan büyük olmalı");
    }
    std::set<int> pwm_channels;
    std::set<int> pins;
    for (const auto& node : read_list(root, "motors")) {
        check_keys(node, {"joint", "driver", "stall_torque", "no_load_speed", "max_torque"});
        const YAML::Node driver = node["driver"];
        if (!driver) {
            fail(node, "'driver' eksik");
        }
        check_keys(driver, {"type", "pwm", "dir"});
        const auto type = read<std::string>(driver, "type");
        if (type != "pwm_dir") {
            fail(driver["type"], "bilinmeyen sürücü '" + type + "'; desteklenen: pwm_dir");
        }
        config.motors.push_back({read<std::string>(node, "joint"),
            {read_pin(driver, "pwm", pwm_channels), read_pin(driver, "dir", pins)},
            {read_positive(node, "stall_torque"), read_positive(node, "no_load_speed"),
             read_positive(node, "max_torque")}});
    }
    for (const auto& node : read_list(root, "encoders")) {
        config.encoders.push_back(read_encoder(node, pins));
    }
    for (const auto& node : read_list(root, "inputs")) {
        config.inputs.push_back(read_input(node, pins));
    }
    for (const auto& node : read_list(root, "outputs")) {
        config.outputs.push_back(read_output(node, pins));
    }
    return config;
}

}  // namespace

Config load_config(const std::string& path)
{
    try {
        return parse(YAML::LoadFile(path));
    } catch (const YAML::BadFile&) {
        throw std::runtime_error("yapılandırma dosyası açılamadı: " + path);
    } catch (const std::exception& error) {
        throw std::runtime_error(path + ": " + error.what());
    }
}

}  // namespace halzebo
