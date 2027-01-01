#include "Syslog.h"

#include <algorithm>

namespace {
const uint32_t OPEN_TIMEOUT_MS = 1000;
const uint32_t ATTEMPT_TIMEOUT_MS = 2000; // open, write and the wait for the close together
const uint32_t LOOKUP_TIMEOUT_MS = 5000;  // a silent name server is reported only after about 21 s
const uint32_t FIRST_RETRY_DELAY_MS = 5000;
const uint32_t LONGEST_RETRY_DELAY_MS = 60000;
const int FACILITY_LOCAL0 = 16;
const uint32_t MAX_UNCONFIRMED_TRIES = 3;
const LogBuffer::Tries NO_TRIES = {0, 0};

// RFC 5424 severity; trace is never sent.
int severityOf(Log::Level level) {
    static const int SEVERITIES[] = {3, 4, 6, 7};
    return SEVERITIES[static_cast<int>(level)];
}

// A dotted IPv4 address: four numbers from 0 to 255 and nothing else.
bool parseAddress(const std::string &text, IpAddress &address) {
    size_t at = 0;
    for (int part = 0; part < 4; part++) {
        if (part > 0 && (at >= text.size() || text[at++] != '.'))
            return false;
        const size_t first = at;
        unsigned value = 0;
        while (at < text.size() && at - first < 3 && text[at] >= '0' && text[at] <= '9')
            value = value * 10 + (text[at++] - '0');
        if (at == first || value > 255)
            return false;
        address.octets[part] = static_cast<uint8_t>(value);
    }
    return at == text.size();
}

// Seconds with three decimals.
std::string uptimeText(uint64_t uptimeMs) {
    const std::string millis = Log::decimal(uptimeMs % 1000);
    return Log::decimal(uptimeMs / 1000) + "." + std::string(3 - millis.size(), '0') + millis;
}
} // namespace

std::string defaultDeviceName(const uint8_t (&mac)[6]) {
    static const char HEX_DIGITS[] = "0123456789abcdef";
    std::string name = "keyble-";
    for (int i = 3; i < 6; i++) {
        name += HEX_DIGITS[mac[i] >> 4];
        name += HEX_DIGITS[mac[i] & 0x0F];
    }
    return name;
}

Syslog::Syslog(SyslogConfig config, void *memory, size_t memorySize, LogBuffer::OldLines oldLines, Clock &clock,
               SyslogConnection &connection, HostLookup &lookup)
    : config(config), buffer(memory, memorySize, clock, oldLines), clock(clock), connection(connection), lookup(lookup),
      address(), hostIsAddress(parseAddress(this->config.host, address)), addressIsKnown(hostIsAddress) {}

void Syslog::append(Log::Level level, const std::string &line) {
    // The levels are declared from the most severe one to the least severe.
    // Raw lock data is logged at trace and stays on the serial port.
    if (level == Log::Level::Trace || level > config.level)
        return;
    buffer.append(level, line);
}

void Syslog::networkJoined() {
    if (addressIsKnown)
        return;
    if (lookupRuns) {
        const HostLookup::Result result = pollLookup();
        if (result == HostLookup::Result::Found)
            return;
        if (result == HostLookup::Result::Pending) {
            // The time without WiFi does not count.
            if (awaitsAnswer)
                awaitLookup();
            return;
        }
    }
    // A failure without WiFi says nothing about the name: ask again, and count nothing.
    startLookup();
}

bool Syslog::waitsForAddress() {
    return lookupRuns && pollLookup() == HostLookup::Result::Pending && awaitsAnswer && !isLookupLate();
}

void Syslog::deliver() {
    buffer.followClock();
    if (!isDue())
        return;
    // A batch that was sent again and again is given up; the next one reports its lines as dropped.
    const LogBuffer::Tries kept = buffer.tries();
    if (kept.count >= MAX_UNCONFIRMED_TRIES)
        buffer.discard(kept.lastSeq);
    const Batch batch = nextBatch();
    if (batch.messages.empty() || !findAddress())
        return;
    // Counted before the attempt, so that one that a crash interrupts counts too.
    const LogBuffer::Tries before = buffer.tries();
    buffer.setTries({batch.lastSeq, before.count + 1});
    const Outcome outcome = send(batch);
    if (outcome != Outcome::Confirmed) {
        if (outcome != Outcome::NotConfirmed)
            buffer.setTries(before); // the batch was not written
        failed(outcome == Outcome::ConnectFailed ? "connect_failed"
               : outcome == Outcome::WriteFailed ? "write_failed"
                                                 : "not_confirmed");
        return;
    }
    buffer.confirm(batch.lastSeq);
    succeeded();
}

// True when the server's address is known, else the lookup goes on.
bool Syslog::findAddress() {
    if (addressIsKnown)
        return true;
    const HostLookup::Result result = lookupRuns ? pollLookup() : HostLookup::Result::Failed;
    if (result == HostLookup::Result::Found)
        return true;
    if (!awaitsAnswer) {
        // A late lookup that still runs is awaited once more.
        if (result == HostLookup::Result::Pending)
            awaitLookup();
        else
            startLookup();
    } else if (result == HostLookup::Result::Failed) {
        giveUpLookup("lookup_failed");
    } else if (isLookupLate()) {
        giveUpLookup("lookup_timeout");
    }
    return false;
}

void Syslog::giveUpLookup(const char *reason) {
    awaitsAnswer = false;
    failed(reason);
}

void Syslog::awaitLookup() {
    awaitsAnswer = true;
    lookupStartedAt = clock.millis();
}

bool Syslog::isLookupLate() {
    return clock.millis() - lookupStartedAt >= LOOKUP_TIMEOUT_MS;
}

void Syslog::startLookup() {
    lookup.start(config.host);
    lookupRuns = true;
    awaitLookup();
}

// The answer so far; a found address is kept.
HostLookup::Result Syslog::pollLookup() {
    const HostLookup::Result result = lookup.poll(address);
    lookupRuns = result == HostLookup::Result::Pending;
    if (result == HostLookup::Result::Found) {
        addressIsKnown = true;
        awaitsAnswer = false;
    }
    return result;
}

// Unsigned arithmetic, so that the clock may wrap.
bool Syslog::isDue() {
    return retryDelayMs == 0 || clock.millis() - failedAt >= retryDelayMs;
}

void Syslog::failed(const char *reason) {
    retryDelayMs = retryDelayMs == 0 ? FIRST_RETRY_DELAY_MS : std::min(2 * retryDelayMs, LONGEST_RETRY_DELAY_MS);
    failedAt = clock.millis();
    addressIsKnown = hostIsAddress; // a name is looked up again
    // Only the change is logged, or the failures would fill the buffer. An outage can be older than this start.
    if (buffer.isFailing())
        return;
    buffer.setFailing(true);
    Log::warning("Log", "delivery_failed", {{"reason", reason}});
}

void Syslog::succeeded() {
    retryDelayMs = 0;
    if (!buffer.isFailing())
        return;
    buffer.setFailing(false);
    Log::info("Log", "delivery_restored");
}

Syslog::Batch Syslog::nextBatch() {
    Batch batch = {std::string(), 0};
    LogBuffer::Line line;
    const uint32_t expected = buffer.nextToDeliver();
    LogBuffer::Tries tries = buffer.tries();
    for (uint32_t seq = expected; buffer.read(seq, line); seq = line.seq + 1) {
        const bool isFirst = batch.messages.empty();
        // Lines evicted since the last read end the batch: the gap has to be seen.
        if (!isFirst && line.seq != seq)
            break;
        // An unconfirmed batch is repeated as it was, unless none of its lines is left.
        if (tries.lastSeq != 0 && line.seq > tries.lastSeq) {
            if (!isFirst)
                break;
            tries = NO_TRIES;
            buffer.setTries(tries);
        }
        std::string message = frame(line.level, line.text, line.uptimeMs, line.seq);
        // The warning stands in the place of the last lost line. At level error it is not sent.
        if (isFirst && line.seq > expected && config.level >= Log::Level::Warning)
            message = frame(Log::Level::Warning,
                            "level=warning area=Log event=lines_dropped count=" + Log::decimal(line.seq - expected),
                            line.uptimeMs, line.seq - 1) +
                      message;
        if (batch.messages.size() + message.size() > SYSLOG_BATCH_BYTES)
            break;
        // Not reserved before: the idle bridge asks every second, and a failed allocation aborts.
        if (isFirst)
            batch.messages.reserve(SYSLOG_BATCH_BYTES);
        batch.messages += message;
        batch.lastSeq = line.seq;
    }
    return batch;
}

std::string Syslog::frame(Log::Level level, const std::string &text, uint64_t uptimeMs, uint32_t seq) const {
    const std::string priority = Log::decimal(FACILITY_LOCAL0 * 8 + severityOf(level));
    const std::string message = "<" + priority + ">1 - " + config.deviceName + " " + config.appName + " - - - " +
                                text + " uptime=" + uptimeText(uptimeMs) + " seq=" + Log::decimal(seq);
    return Log::decimal(message.size()) + " " + message;
}

Syslog::Outcome Syslog::send(const Batch &batch) {
    const uint32_t startedAt = clock.millis();
    const auto timeLeft = [&]() -> uint32_t {
        const uint32_t spent = clock.millis() - startedAt;
        return spent < ATTEMPT_TIMEOUT_MS ? ATTEMPT_TIMEOUT_MS - spent : 0;
    };
    Outcome outcome = Outcome::Confirmed;
    if (!connection.open(address, config.port, OPEN_TIMEOUT_MS))
        outcome = Outcome::ConnectFailed;
    else if (!connection.write(batch.messages, timeLeft()))
        outcome = Outcome::WriteFailed;
    else if (!connection.waitForReceiverToClose(timeLeft()))
        outcome = Outcome::NotConfirmed;
    connection.close();
    return outcome;
}
