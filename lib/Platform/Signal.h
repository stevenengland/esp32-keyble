#ifndef PLATFORM_SIGNAL_H
#define PLATFORM_SIGNAL_H

#include <cstdint>

// One task tells another that something happened. FreeRTOS binary semaphore on
// the board. Native test builds are single-threaded, so there is nobody to wait
// for and wait() returns at once.
class Signal {
public:
    Signal();
    ~Signal();
    Signal(const Signal &) = delete;
    Signal &operator=(const Signal &) = delete;

    void notify();
    // True if the signal was raised (it is consumed), false after the timeout.
    bool wait(uint32_t timeoutMs);

private:
    void *handle;
};

#endif // PLATFORM_SIGNAL_H
