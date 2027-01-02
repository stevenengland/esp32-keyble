#ifndef PLATFORM_MUTEX_H
#define PLATFORM_MUTEX_H

#include <cstdint>

// FreeRTOS mutex on the board. Native test builds are single-threaded: there, nobody
// can give it back while take() waits, so a mutex that is held fails at once.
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

// Holds a Mutex for one scope, if it could be taken. Only a lock that was
// really taken is given back.
class MutexLock {
public:
    MutexLock(Mutex &mutex, uint32_t timeoutMs) : mutex(mutex), held(mutex.take(timeoutMs)) {}
    ~MutexLock() {
        if (held)
            mutex.give();
    }
    MutexLock(const MutexLock &) = delete;
    MutexLock &operator=(const MutexLock &) = delete;

    bool isHeld() const { return held; }

private:
    Mutex &mutex;
    bool held;
};

#endif // PLATFORM_MUTEX_H
