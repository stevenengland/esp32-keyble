#include "LogBuffer.h"

#include <algorithm>
#include <atomic>
#include <cstring>

const size_t LogBuffer::MAX_LINE_BYTES;

// A record in the ring is this header and behind it the text. It can start at any
// offset and wrap at the end of the ring, so it is always copied, never pointed to.
// Without padding, so that its checksum covers every byte.
struct LogBuffer::Header {
    uint64_t uptimeMs;
    uint32_t seq;
    uint32_t length; // of the text
    uint32_t level;
    uint32_t checksum; // over the text and then over the fields before this one
};

namespace {
const uint32_t STATE_VERSION = 2; // raise it when State or Header changes

const uint32_t FNV_START = 2166136261u;

// FNV-1a; `hash` is the result so far, to go on with more data.
uint32_t fnv1a(const void *data, size_t length, uint32_t hash = FNV_START) {
    for (size_t i = 0; i < length; i++)
        hash = (hash ^ static_cast<const uint8_t *>(data)[i]) * 16777619u;
    return hash;
}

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

LogBuffer::LogBuffer(void *memory, size_t size, Clock &clock, OldLines oldLines)
    : copies(static_cast<State *>(memory)), ring(static_cast<uint8_t *>(memory) + COPIES * sizeof(State)),
      ringSize(size - COPIES * sizeof(State)), clock(clock) {
    if (oldLines == OldLines::Keep && restore()) {
        dropDamagedLines();
        commit();
        return;
    }
    // Or an old copy with a higher number would win at the next start.
    memset(copies, 0, COPIES * sizeof(State));
    state = State{STATE_VERSION, 0, 0, 1, 1, 1, {0, 0}, 0, 0, 0};
    commit();
}

uint32_t LogBuffer::checksumOf(const State &state) {
    return fnv1a(&state, offsetof(State, checksum));
}

// Takes the newer of the copies that a commit completed. False when there is none.
bool LogBuffer::restore() {
    const State *newest = nullptr;
    for (const State *copy = copies; copy != copies + COPIES; copy++) {
        const bool isComplete = copy->version == STATE_VERSION && copy->checksum == checksumOf(*copy) &&
                                copy->start < ringSize && copy->used <= ringSize;
        if (isComplete && (!newest || copy->number > newest->number))
            newest = copy;
    }
    if (newest)
        state = *newest;
    return newest != nullptr;
}

uint32_t LogBuffer::checksumOf(const Header &header, uint32_t textChecksum) {
    return fnv1a(&header, offsetof(Header, checksum), textChecksum);
}

uint32_t LogBuffer::textChecksumInRing(size_t at, size_t length) const {
    at %= ringSize;
    const size_t first = std::min(length, ringSize - at);
    return fnv1a(ring, length - first, fnv1a(ring + at, first));
}

// Trusts no byte of the records. A damaged line goes with all older ones, so that the kept lines
// have no gap inside and the newest ones, which explain a crash, survive. When the lengths do not
// lead to the end, all lines go. The numbers then show the loss.
void LogBuffer::dropDamagedLines() {
    size_t offset = 0;   // of the record to check, behind the oldest one
    size_t keepFrom = 0; // behind the last damaged record
    uint32_t keepSeq = state.oldestSeq;
    uint32_t seq = state.oldestSeq;
    Header header;
    while (offset < state.used) {
        copyOut(ring, ringSize, state.start + offset, &header, sizeof(header));
        const size_t size = sizeof(header) + header.length;
        if (header.length > MAX_LINE_BYTES || size > state.used - offset)
            break;
        const uint32_t textChecksum = textChecksumInRing(state.start + offset + sizeof(header), header.length);
        const bool isIntact = header.level <= static_cast<uint32_t>(Log::Level::Debug) && header.seq == seq &&
                              header.checksum == checksumOf(header, textChecksum);
        offset += size;
        seq++;
        if (!isIntact) {
            keepFrom = offset;
            keepSeq = seq;
        }
    }
    if (offset != state.used || seq != state.nextSeq) {
        state.start = 0;
        state.used = 0;
        state.oldestSeq = state.nextSeq;
        return;
    }
    state.start = (state.start + keepFrom) % ringSize;
    state.used -= keepFrom;
    state.oldestSeq = keepSeq;
}

// Writes the state over the older copy, so that a crash in the middle leaves the newer one.
void LogBuffer::commit() {
    state.number++;
    state.checksum = checksumOf(state);
    // The fences keep the compiler from moving the copies of the lines across this one.
    std::atomic_signal_fence(std::memory_order_seq_cst);
    copies[state.number % COPIES] = state;
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

void LogBuffer::removeOldest() {
    Header header;
    copyOut(ring, ringSize, state.start, &header, sizeof(header));
    const size_t size = sizeof(header) + header.length;
    state.start = (state.start + size) % ringSize;
    state.used -= size;
    state.oldestSeq++;
}

void LogBuffer::removeUpTo(uint32_t lastSeq) {
    while (state.used > 0 && state.oldestSeq <= lastSeq)
        removeOldest();
}

// The milliseconds since boot, from a clock that wraps after 49.7 days.
uint64_t LogBuffer::followedMillis() {
    const uint32_t now = clock.millis();
    if (now < lastMillis)
        clockWraps++;
    lastMillis = now;
    return static_cast<uint64_t>(clockWraps) << 32 | now;
}

void LogBuffer::append(Log::Level level, const std::string &text) {
    const uint32_t length = static_cast<uint32_t>(std::min(text.size(), MAX_LINE_BYTES));
    const size_t size = sizeof(Header) + length;
    const uint32_t textChecksum = fnv1a(text.data(), length); // before the lock, to keep it short
    MutexLock lock(mutex, UINT32_MAX);
    if (state.used + size > ringSize) {
        while (state.used + size > ringSize)
            removeOldest();
        commit(); // before their bytes are overwritten
    }
    Header header = {followedMillis(), state.nextSeq, length, static_cast<uint32_t>(level), 0};
    header.checksum = checksumOf(header, textChecksum);
    const size_t at = state.start + state.used;
    copyIn(ring, ringSize, at, &header, sizeof(header));
    copyIn(ring, ringSize, at + sizeof(header), text.data(), length);
    state.used += size;
    state.nextSeq++;
    commit();
}

void LogBuffer::followClock() {
    MutexLock lock(mutex, UINT32_MAX);
    followedMillis();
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
        line.level = static_cast<Log::Level>(header.level);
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
    removeUpTo(lastSeq);
    state.tries = {0, 0};
    commit();
}

void LogBuffer::discard(uint32_t lastSeq) {
    MutexLock lock(mutex, UINT32_MAX);
    removeUpTo(lastSeq);
    state.tries = {0, 0};
    commit();
}

LogBuffer::Tries LogBuffer::tries() {
    MutexLock lock(mutex, UINT32_MAX);
    return state.tries;
}

void LogBuffer::setTries(Tries tries) {
    MutexLock lock(mutex, UINT32_MAX);
    state.tries = tries;
    commit();
}

bool LogBuffer::isFailing() {
    MutexLock lock(mutex, UINT32_MAX);
    return state.isFailing != 0;
}

void LogBuffer::setFailing(bool isFailing) {
    MutexLock lock(mutex, UINT32_MAX);
    state.isFailing = isFailing ? 1 : 0;
    commit();
}
