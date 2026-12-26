#include "Config.hh"

#include <algorithm>
#include <cmath>
#include <initializer_list>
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

Config parse(const YAML::Node& root)
{
    check_keys(root, {"app", "period_us", "motors", "encoders"});
    Config config;
    config.app = read<std::string>(root, "app");
    config.period_us = read<std::int64_t>(root, "period_us");
    if (config.period_us <= 0) {
        fail(root["period_us"], "'period_us' sıfırdan büyük olmalı");
    }
    for (const auto& node : read_list(root, "motors")) {
        check_keys(node, {"joint", "stall_torque", "no_load_speed", "max_torque"});
        config.motors.push_back({read<std::string>(node, "joint"),
            {read_positive(node, "stall_torque"), read_positive(node, "no_load_speed"),
             read_positive(node, "max_torque")}});
    }
    for (const auto& node : read_list(root, "encoders")) {
        check_keys(node, {"joint", "ticks_per_rev"});
        config.encoders.push_back({read<std::string>(node, "joint"),
                                   read_positive(node, "ticks_per_rev")});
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
