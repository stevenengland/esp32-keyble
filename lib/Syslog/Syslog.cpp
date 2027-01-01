#include "Syslog.h"

namespace {
const uint32_t OPEN_TIMEOUT_MS = 1000;
const uint32_t ATTEMPT_TIMEOUT_MS = 2000; // open, write and the wait for the close together
const int FACILITY_LOCAL0 = 16;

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

Syslog::Syslog(SyslogConfig config, void *memory, size_t memorySize, Clock &clock, SyslogConnection &connection,
               HostLookup &)
    : config(config), buffer(memory, memorySize, clock), clock(clock), connection(connection), address() {
    parseAddress(this->config.host, address);
}

void Syslog::append(Log::Level level, const std::string &line) {
    // The levels are declared from the most severe one to the least severe.
    // Raw lock data is logged at trace and stays on the serial port.
    if (level == Log::Level::Trace || level > config.level)
        return;
    buffer.append(level, line);
}

void Syslog::deliver() {
    buffer.followClock();
    const Batch batch = nextBatch();
    if (!batch.messages.empty() && send(batch))
        buffer.confirm(batch.lastSeq);
}

Syslog::Batch Syslog::nextBatch() {
    Batch batch = {std::string(), 0};
    batch.messages.reserve(SYSLOG_BATCH_BYTES);
    LogBuffer::Line line;
    const uint32_t expected = buffer.nextToDeliver();
    for (uint32_t seq = expected; buffer.read(seq, line); seq = line.seq + 1) {
        const bool isFirst = batch.messages.empty();
        // Lines evicted since the last read end the batch: the gap has to be seen.
        if (!isFirst && line.seq != seq)
            break;
        std::string message = frame(line.level, line.text, line.uptimeMs, line.seq);
        // The warning stands in the place of the last lost line. At level error it is not sent.
        if (isFirst && line.seq > expected && config.level >= Log::Level::Warning)
            message = frame(Log::Level::Warning,
                            "level=warning area=Log event=lines_dropped count=" + Log::decimal(line.seq - expected),
                            line.uptimeMs, line.seq - 1) +
                      message;
        if (batch.messages.size() + message.size() > SYSLOG_BATCH_BYTES)
            break;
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

bool Syslog::send(const Batch &batch) {
    const uint32_t startedAt = clock.millis();
    const auto timeLeft = [&]() -> uint32_t {
        const uint32_t spent = clock.millis() - startedAt;
        return spent < ATTEMPT_TIMEOUT_MS ? ATTEMPT_TIMEOUT_MS - spent : 0;
    };
    const bool confirmed = connection.open(address, config.port, OPEN_TIMEOUT_MS) &&
                           connection.write(batch.messages, timeLeft()) &&
                           connection.waitForReceiverToClose(timeLeft());
    connection.close();
    return confirmed;
}
