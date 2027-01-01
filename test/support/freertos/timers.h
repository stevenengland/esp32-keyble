#ifndef TEST_SUPPORT_FREERTOS_TIMERS_H
#define TEST_SUPPORT_FREERTOS_TIMERS_H

// Timers that never fire, for the native build of lib/Esp32Ble.
using TimerHandle_t = void *;
using TimerCallbackFunction_t = void (*)(TimerHandle_t);
#define pdFALSE 0
#define pdMS_TO_TICKS(ms) (ms)

inline TimerHandle_t xTimerCreate(const char *, unsigned, int, void *id, TimerCallbackFunction_t) { return id; }
inline void *pvTimerGetTimerID(TimerHandle_t timer) { return timer; }
inline void xTimerStart(TimerHandle_t, unsigned) {}
inline void xTimerStop(TimerHandle_t, unsigned) {}
inline void xTimerDelete(TimerHandle_t, unsigned) {}

#endif // TEST_SUPPORT_FREERTOS_TIMERS_H
