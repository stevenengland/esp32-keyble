#ifndef TEST_SUPPORT_FAKE_CLOCK_H
#define TEST_SUPPORT_FAKE_CLOCK_H

#include <functional>
#include "Clock.h"

// Virtual time. delay() advances it and lets "other tasks" run via whileWaiting,
// the way the BLE stack and the lock worker keep running while the board sleeps.
class FakeClock : public Clock {
public:
    uint32_t millis() override {
        if (whileReading)
            whileReading();
        return now;
    }

    void delay(uint32_t ms) override {
        now += ms;
        if (whileWaiting)
            whileWaiting();
    }

    void advance(uint32_t ms) { now += ms; }

    std::function<void()> whileWaiting;
    std::function<void()> whileReading; // what happens while another part reads the clock

private:
    uint32_t now = 1000;
};

#endif // TEST_SUPPORT_FAKE_CLOCK_H
