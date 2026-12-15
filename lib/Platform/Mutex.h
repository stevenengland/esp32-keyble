#ifndef PLATFORM_MUTEX_H
#define PLATFORM_MUTEX_H

#include <cstdint>

// FreeRTOS mutex on the board. Native test builds are single-threaded, so
// there it always succeeds.
class Mutex {
public:
    Mutex();
    Mutex(const Mutex &) = delete;
    Mutex &operator=(const Mutex &) = delete;

    bool take(uint32_t timeoutMs);
    void give();

private:
    void *handle;
};

#endif // PLATFORM_MUTEX_H
