/// @file App.hh
/// @brief Derlenmiş MCU uygulamasını (.so) yükler.

#pragma once

#include <cstdint>
#include <string>

#include "halzebo/host.h"

namespace halzebo {

class App {
public:
    /// Dosya yüklenemezse nedenini söyleyen std::runtime_error atar.
    App(const std::string& library, const halzebo_host_t& host);
    ~App();
    App(const App&) = delete;
    App& operator=(const App&) = delete;

    void init() const { app_.init(); }
    void step() const { app_.step(); }
    void update(void* ecm, std::uint64_t model) const { app_.update(ecm, model); }

private:
    void* handle_;
    halzebo_app_t app_{};
};

}  // namespace halzebo
