#ifndef PLATFORM_EVENT_QUEUE_H
#define PLATFORM_EVENT_QUEUE_H

#include <cstddef>

// A bounded queue of fixed-size, trivially copyable items for handing events from
// one task to another. push() and pop() never wait and never allocate on the
// board (FreeRTOS queue), so a time-critical task such as the BLE host task can
// use push() safely. Native test builds are single-threaded.
class EventQueue {
public:
    EventQueue(size_t itemSize, size_t capacity);
    ~EventQueue();
    EventQueue(const EventQueue &) = delete;
    EventQueue &operator=(const EventQueue &) = delete;

    // False when the queue is full: the item is dropped.
    bool push(const void *item);
    // False when the queue is empty.
    bool pop(void *item);

private:
    struct Impl;
    Impl *impl;
};

#endif // PLATFORM_EVENT_QUEUE_H
