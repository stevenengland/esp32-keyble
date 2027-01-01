#ifndef SYSLOG_H
#define SYSLOG_H

#include <cstddef>
#include <cstdint>
#include <string>
#include "Clock.h"
#include "Log.h"
#include "LogBuffer.h"
#include "SyslogPorts.h"

// The block that holds the waiting lines; see docs/syslog-hardware-checks.md.
const size_t SYSLOG_BUFFER_BYTES = 8192;
const size_t SYSLOG_BATCH_BYTES = 4096;

struct SyslogConfig {
    std::string host; // a name or an IPv4 address
    uint16_t port;
    Log::Level level; // the least severe level that is sent; trace never is
    std::string appName;
    std::string deviceName;
};

// Sends the log to a syslog server: RFC 5424 over TCP with octet counting, one
// connection per batch. A batch counts as delivered when the receiver closes the
// connection after it. That proves it was read, not that it was stored.
class Syslog {
public:
    // The memory must be aligned to 8 bytes and is used as long as the client lives.
    Syslog(SyslogConfig config, void *memory, size_t memorySize, LogBuffer::OldLines oldLines, Clock &clock,
           SyslogConnection &connection, HostLookup &lookup);

    // From any task. Only copies the line: it never sends and never logs.
    void append(Log::Level level, const std::string &line);

    // From the loop task only.
    // A server given by name can be looked up now. A lookup that still runs gets its full time again.
    void networkJoined();
    // True while the lookup has no answer and is not late. Never blocks.
    bool waitsForAddress();
    // At most one attempt, at most 2 seconds. Does nothing when no line waits or the retry is not due.
    void deliver();

private:
    struct Batch {
        std::string messages;
        uint32_t lastSeq;
    };

    bool isDue();
    bool findAddress();
    void startLookup();
    void awaitLookup();
    void giveUpLookup(const char *reason);
    bool isLookupLate();
    HostLookup::Result pollLookup();
    Batch nextBatch();
    std::string frame(Log::Level level, const std::string &text, uint64_t uptimeMs, uint32_t seq) const;
    const char *send(const Batch &batch); // null when the receiver confirmed, else the reason
    void countTry(uint32_t lastSeq);
    void forgetTries();
    void failed(const char *reason);
    void succeeded();

    SyslogConfig config;
    LogBuffer buffer;
    Clock &clock;
    SyslogConnection &connection;
    HostLookup &lookup;

    IpAddress address;
    bool hostIsAddress;
    bool addressIsKnown;
    bool lookupRuns = false;   // started, and its answer not read yet
    bool awaitsAnswer = false; // the current attempt still waits for it
    uint32_t lookupStartedAt = 0;

    bool isFailing = false;
    uint32_t retryDelayMs = 0; // 0: no failure to wait for
    uint32_t failedAt = 0;
    uint32_t unconfirmedLastSeq = 0; // last line of a batch that was written but not confirmed; 0: none
    int unconfirmedTries = 0;
};

// keyble- and the last three bytes of the board's MAC address.
std::string defaultDeviceName(const uint8_t (&mac)[6]);

#endif // SYSLOG_H
