#include "Signal.h"

#ifdef ESP_PLATFORM
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

Signal::Signal() : handle(xSemaphoreCreateBinary()) {}

Signal::~Signal() {
    vSemaphoreDelete(static_cast<SemaphoreHandle_t>(handle));
}

void Signal::notify() {
    xSemaphoreGive(static_cast<SemaphoreHandle_t>(handle));
}

bool Signal::wait(uint32_t timeoutMs) {
    return xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle), timeoutMs / portTICK_PERIOD_MS) == pdTRUE;
}
#else
Signal::Signal() : handle(nullptr) {}

Signal::~Signal() {}

void Signal::notify() {}

bool Signal::wait(uint32_t) {
    return true;
}
#endif
