/// @file run_app.hpp
/// @brief Uygulamayı 10 ms'de bir çalıştıran görev.

#pragma once

#include "esp_err.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace tamr {

/// Uygulama 1. çekirdekte tek başınadır; USB ve sistem işleri 0. çekirdektedir. `app` ve
/// kartı program boyunca yaşamalıdır.
template <class Application>
void run_app(Application& app)
{
    const auto task = [](void* argument) {
        auto& application = *static_cast<Application*>(argument);
        application.init();
        ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
        TickType_t wake = xTaskGetTickCount();
        for (;;) {
            xTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
            application.step();
            esp_task_wdt_reset();
        }
    };
    const BaseType_t created = xTaskCreatePinnedToCore(
        task, "app", 4096, &app, configMAX_PRIORITIES - 2, nullptr, 1);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}

}  // namespace tamr
