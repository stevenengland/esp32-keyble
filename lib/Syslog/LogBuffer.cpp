#include "LogBuffer.h"

#include <algorithm>
#include <cstring>

const size_t LogBuffer::MAX_LINE_BYTES;

// A record in the ring is this header and behind it the text. It can start at any
// offset and wrap at the end of the ring, so it is always copied, never pointed to.
struct LogBuffer::Header {
    uint16_t length; // of the text
    Log::Level level;
    uint32_t seq;
    uint64_t uptimeMs;
};

namespace {
// Copies to or from the ring; `at` may lie beyond its end.
void copyIn(uint8_t *ring, size_t ringSize, size_t at, const void *data, size_t length) {
    at %= ringSize;
    const size_t first = std::min(length, ringSize - at);
    memcpy(ring + at, data, first);
    memcpy(ring, static_cast<const uint8_t *>(data) + first, length - first);
}

void copyOut(const uint8_t *ring, size_t ringSize, size_t at, void *data, size_t length) {
    at %= ringSize;
    const size_t first = std::min(length, ringSize - at);
    memcpy(data, ring + at, first);
    memcpy(static_cast<uint8_t *>(data) + first, ring, length - first);
}
} // namespace

// All that is kept, besides the records behind it. Offsets and numbers only.
struct LogBuffer::State {
    size_t start;           // offset of the oldest record
    size_t used;            // bytes of all records
    uint32_t oldestSeq;     // equal to nextSeq when there is no record
    uint32_t nextSeq;
    uint32_t nextToDeliver;
    uint32_t lastMillis;    // the last clock reading
    uint32_t clockWraps;    // how often the clock started again

    // The milliseconds since boot, from a clock that wraps after 49.7 days.
    uint64_t follow(uint32_t now) {
        if (now < lastMillis)
            clockWraps++;
        lastMillis = now;
        return static_cast<uint64_t>(clockWraps) << 32 | now;
    }

    void removeOldest(const uint8_t *ring, size_t ringSize) {
        Header header;
        copyOut(ring, ringSize, start, &header, sizeof(header));
        const size_t size = sizeof(header) + header.length;
        start = (start + size) % ringSize;
        used -= size;
        oldestSeq++;
    }

    void removeUpTo(uint32_t lastSeq, const uint8_t *ring, size_t ringSize) {
        while (used > 0 && oldestSeq <= lastSeq)
            removeOldest(ring, ringSize);
    }
};

LogBuffer::LogBuffer(void *memory, size_t size, Clock &clock)
    : state(*static_cast<State *>(memory)), ring(static_cast<uint8_t *>(memory) + sizeof(State)),
      ringSize(size - sizeof(State)), clock(clock) {
    state = State{0, 0, 1, 1, 1, 0, 0};
}

void LogBuffer::append(Log::Level level, const std::string &text) {
    const uint16_t length = static_cast<uint16_t>(std::min(text.size(), MAX_LINE_BYTES));
    const size_t size = sizeof(Header) + length;
    MutexLock lock(mutex, UINT32_MAX);
    while (state.used + size > ringSize)
        state.removeOldest(ring, ringSize);
    const Header header = {length, level, state.nextSeq++, state.follow(clock.millis())};
    const size_t at = state.start + state.used;
    copyIn(ring, ringSize, at, &header, sizeof(header));
    copyIn(ring, ringSize, at + sizeof(header), text.data(), length);
    state.used += size;
}

void LogBuffer::followClock() {
    MutexLock lock(mutex, UINT32_MAX);
    state.follow(clock.millis());
}

bool LogBuffer::read(uint32_t seq, Line &line) {
    line.text.reserve(MAX_LINE_BYTES); // so that nothing is allocated under the lock
    MutexLock lock(mutex, UINT32_MAX);
    Header header;
    for (size_t offset = 0; offset < state.used; offset += sizeof(header) + header.length) {
        copyOut(ring, ringSize, state.start + offset, &header, sizeof(header));
        if (header.seq < seq)
            continue;
        line.text.resize(header.length);
        copyOut(ring, ringSize, state.start + offset + sizeof(header), &line.text[0], header.length);
        line.level = header.level;
        line.seq = header.seq;
        line.uptimeMs = header.uptimeMs;
        return true;
    }
    return false;
}

uint32_t LogBuffer::nextToDeliver() {
    MutexLock lock(mutex, UINT32_MAX);
    return state.nextToDeliver;
}

void LogBuffer::confirm(uint32_t lastSeq) {
    MutexLock lock(mutex, UINT32_MAX);
    state.nextToDeliver = lastSeq + 1;
    state.removeUpTo(lastSeq, ring, ringSize);
}

void LogBuffer::discard(uint32_t lastSeq) {
    MutexLock lock(mutex, UINT32_MAX);
    state.removeUpTo(lastSeq, ring, ringSize);
}
