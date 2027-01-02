#include "Mutex.h"

#ifdef ESP_PLATFORM
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

Mutex::Mutex() : handle(xSemaphoreCreateMutex()) {}

bool Mutex::take(uint32_t timeoutMs) {
    return xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle), timeoutMs / portTICK_PERIOD_MS) == pdTRUE;
}

void Mutex::give() {
    xSemaphoreGive(static_cast<SemaphoreHandle_t>(handle));
}
#else
Mutex::Mutex() : handle(nullptr) {}

bool Mutex::take(uint32_t) {
    if (handle)
        return false;
    handle = this;
    return true;
}

void Mutex::give() {
    handle = nullptr;
}
#endif
