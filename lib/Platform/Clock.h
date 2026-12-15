#ifndef PLATFORM_CLOCK_H
#define PLATFORM_CLOCK_H

#include <cstdint>

// Monotonic time since boot plus blocking waits (Arduino millis()/delay()).
class Clock {
public:
    virtual ~Clock() = default;
    virtual uint32_t millis() = 0;
    virtual void delay(uint32_t ms) = 0;
};

#endif // PLATFORM_CLOCK_H
