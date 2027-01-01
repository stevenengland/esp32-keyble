#ifndef LOG_BUFFER_H
#define LOG_BUFFER_H

#include <cstddef>
#include <cstdint>
#include <string>
#include "Clock.h"
#include "Log.h"
#include "Mutex.h"

// The lines that wait for delivery, oldest first, in one block of memory from
// outside. Every line gets the next number, so a gap in the numbers means lost
// lines. When the block is full, the oldest lines make room. Usable from any
// task; the lock is held only while a line is copied.
//
// A restart keeps the lines and their numbers when the block is not cleared. The
// clock starts again, so a kept line carries the uptime of the start that logged
// it. A crash in the middle of a change leaves the state before or after it. An
// append into a full block is two changes: the oldest lines make room, then the
// new line comes.
class LogBuffer {
public:
    struct Line {
        Log::Level level;
        uint32_t seq;
        uint64_t uptimeMs;
        std::string text;
    };
    static const size_t MAX_LINE_BYTES = 512; // the rest is cut off
    // What to do with the lines in the block: drop them all, or keep what passes the checks.
    enum class OldLines { Drop, Keep };
    // The sends of one batch that were not confirmed. The caller counts them; they are stored here, so that
    // they are kept with the lines. confirm() and discard() clear them, in one change with the lines.
    struct Tries {
        uint32_t lastSeq; // of the batch; 0: none
        uint32_t count;
    };

    // The block must be aligned to 8 bytes. All state that is kept is in it, without pointers.
    LogBuffer(void *memory, size_t size, Clock &clock, OldLines oldLines);

    void append(Log::Level level, const std::string &text);

    // The clock starts again after 49.7 days. Call this more often than that, so that the uptime
    // stays right when no line is logged for so long.
    void followClock();

    // The first line whose number is `seq` or higher. False when there is none.
    bool read(uint32_t seq, Line &line);
    // The lowest number that did not arrive and was not reported as lost yet. When the oldest
    // line here has a higher number, the lines between were lost.
    uint32_t nextToDeliver();
    // The lines up to this number arrived.
    void confirm(uint32_t lastSeq);
    // The lines up to this number are given up. They become lost lines.
    void discard(uint32_t lastSeq);
    Tries tries();
    void setTries(Tries tries);
    // True from a failed delivery until one works. The caller sets it; it is stored here, so that an
    // outage that began before a restart is known after it.
    bool isFailing();
    void setFailing(bool isFailing);

private:
    struct Header;
    // All that survives a restart, besides the records behind it. Fixed-size
    // numbers only, without padding and without pointers.
    struct State {
        uint32_t version;
        uint32_t start;         // offset of the oldest record
        uint32_t used;          // bytes of all records
        uint32_t oldestSeq;     // equal to nextSeq when there is no record
        uint32_t nextSeq;
        uint32_t nextToDeliver;
        Tries tries;
        uint32_t isFailing;     // 0 or 1
        uint32_t number;        // counts the commits; the copy with the higher one is newer
        uint32_t checksum;      // over all fields before it
    };
    static const int COPIES = 2;

    static uint32_t checksumOf(const State &state);
    bool restore();
    void dropDamagedLines();
    uint32_t textChecksumInRing(size_t at, size_t length) const;
    static uint32_t checksumOf(const Header &header, uint32_t textChecksum);
    void commit();
    void removeOldest();
    void removeUpTo(uint32_t lastSeq);
    uint64_t followedMillis();

    State state;
    State *const copies; // in the block, written in turn
    uint8_t *const ring;
    const size_t ringSize;
    Clock &clock;
    uint32_t lastMillis = 0; // the last clock reading
    uint32_t clockWraps = 0; // how often the clock started again
    Mutex mutex;
};

#endif // LOG_BUFFER_H
