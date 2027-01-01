#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <random>
#include <string>
#include <unity.h>
#include <vector>
#include "FakeClock.h"
#include "FakeSyslogNetwork.h"
#include "Log.h"
#include "ReceiverClose.h"
#include "Syslog.h"
#include "SyslogSettings.h"

namespace {
using Behavior = FakeSyslogConnection::Behavior;
const uint32_t SECOND_MS = 1000;
const std::string SERVER_ADDRESS = "192.0.2.1";
const std::string SERVER_NAME = "syslog.example";

using Memory = std::array<uint8_t, SYSLOG_BUFFER_BYTES>;

// The syslog client on a fake network, wired to the log the way src/main.cpp does it.
struct SyslogOnFakeNetwork {
    FakeClock clock;
    FakeSyslogConnection receiver{clock};
    FakeHostLookup lookup;
    alignas(8) Memory memory;
    std::vector<std::string> serial; // every line, as on the serial port
    Syslog syslog;

    explicit SyslogOnFakeNetwork(Log::Level level = Log::Level::Info, const std::string &host = SERVER_ADDRESS,
                                 size_t memorySize = SYSLOG_BUFFER_BYTES)
        : SyslogOnFakeNetwork(Memory(), LogBuffer::OldLines::Drop, level, host, memorySize) {}

    // The next start of a bridge that left this in its memory.
    SyslogOnFakeNetwork(const Memory &left, LogBuffer::OldLines oldLines, Log::Level level = Log::Level::Info,
                        const std::string &host = SERVER_ADDRESS, size_t memorySize = SYSLOG_BUFFER_BYTES)
        : memory(left), syslog({host, 514, level, "esp32-keyble", "keyble-a1b2c3"}, memory.data(), memorySize, oldLines,
                               clock, receiver, lookup) {
        Log::setSink([this](Log::Level lineLevel, const std::string &line) {
            serial.push_back(line);
            syslog.append(lineLevel, line);
        });
    }
    ~SyslogOnFakeNetwork() { Log::setSink(nullptr); }
    SyslogOnFakeNetwork(const SyslogOnFakeNetwork &) = delete;
    SyslogOnFakeNetwork &operator=(const SyslogOnFakeNetwork &) = delete;

    // Logs short info lines n=<first> to n=<last>.
    void logLines(int first, int last) {
        for (int n = first; n <= last; n++)
            Log::info("Log", "test_line", {{"n", n}});
    }

    void deliverAfter(uint32_t ms) {
        clock.advance(ms);
        syslog.deliver();
    }

    int serialLinesWith(const std::string &fragment) const {
        int lines = 0;
        for (const std::string &line : serial)
            if (line.find(fragment) != std::string::npos)
                lines++;
        return lines;
    }
};

bool contains(const std::string &text, const std::string &fragment) {
    return text.find(fragment) != std::string::npos;
}

// The number a line ends with.
uint32_t seqOf(const std::string &line) {
    const std::string name = " seq=";
    const size_t at = line.rfind(name);
    TEST_ASSERT_TRUE_MESSAGE(at != std::string::npos, "line without a number");
    return std::stoul(line.substr(at + name.size()));
}

// Memory for about 15 test lines.
const size_t SMALL_BUFFER_BYTES = 1064;

// The value of count= in a lines_dropped line.
uint32_t droppedCountOf(const std::string &line) {
    const std::string name = " event=lines_dropped count=";
    const size_t at = line.find(name);
    TEST_ASSERT_TRUE_MESSAGE(at != std::string::npos, "no lines_dropped line");
    return std::stoul(line.substr(at + name.size()));
}

// What a bridge leaves in its memory when it stops after `run`.
Memory memoryAfter(const std::function<void(SyslogOnFakeNetwork &)> &run, size_t memorySize = SYSLOG_BUFFER_BYTES) {
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_ADDRESS, memorySize);
    run(net);
    return net.memory;
}

const std::ptrdiff_t RECORD_HEADER_BYTES = 24; // in front of the text of each line

// Where the text of the line n=<n> starts in the memory.
Memory::iterator findLine(Memory &memory, int n) {
    const std::string text = "level=info area=Log event=test_line n=" + Log::decimal(n);
    const Memory::iterator at = std::search(memory.begin(), memory.end(), text.begin(), text.end());
    TEST_ASSERT_TRUE_MESSAGE(at != memory.end(), "the line is not in the memory");
    return at;
}

const IpAddress FOUND_ADDRESS = {{198, 51, 100, 7}};

// What the compiler says about the settings header with these macros; empty when it accepts them.
// The tests run in the project folder.
std::string compileSettingsWith(const std::string &macros) {
    const std::string command =
        "g++ -std=c++11 -fsyntax-only -x c++ -Ilib/Platform " + macros + " lib/Syslog/SyslogSettings.h 2>&1";
    FILE *compiler = popen(command.c_str(), "r");
    TEST_ASSERT_NOT_NULL(compiler);
    std::string output;
    char part[256];
    while (fgets(part, sizeof(part), compiler))
        output += part;
    return pclose(compiler) == 0 ? "" : output;
}
// A receiver that closes, and may answer the bridge's bytes with a reset right after that, as lwIP
// shows it: a read reports the reset only when it has arrived by then. A read that has reached the
// end of the stream closes the connection in full, and a later reset leaves no trace.
struct ClosingReceiver {
    static const int NEVER = -1;

    int dataReads;    // how often it sends something before it closes
    bool closes;
    int resetAfterMs; // after the close
    uint32_t leftMs;  // of the attempt, when the close arrives

    bool closesFirst = false; // before the bridge has closed its side
    bool bridgeClosed = false;
    FakeClock clock{};
    uint32_t closedAt = clock.millis();

    bool closeSendingSide() {
        bridgeClosed = true;
        return true;
    }

    bool waitToRead() { return dataReads > 0 || closes; }
    uint32_t timeLeftMs() {
        const uint32_t spent = clock.millis() - closedAt;
        return spent < leftMs ? leftMs - spent : 0;
    }
    void pause(uint32_t ms) { clock.advance(ms); }

    Received receive() {
        if (!bridgeClosed && !closesFirst)
            return Received::Nothing;
        if (dataReads > 0) {
            dataReads--;
            return Received::Data;
        }
        const bool reset = resetAfterMs != NEVER && clock.millis() - closedAt >= static_cast<uint32_t>(resetAfterMs);
        return reset ? Received::Failure : Received::EndOfStream;
    }

    // What the bridge makes of it.
    bool confirms() {
        return closesWithoutReset([&] { return closeSendingSide(); }, [&] { return waitToRead(); },
                                  [&] { return timeLeftMs(); }, [&](uint32_t ms) { pause(ms); },
                                  [&] { return receive(); });
    }
};
} // namespace

void setUp() {}

void tearDown() {}

void test_a_log_line_arrives_as_a_counted_rfc5424_message() {
    // Given a bridge that has been up for 12.345 seconds
    SyslogOnFakeNetwork net;
    net.clock.advance(11345);

    // When a line is logged and delivered
    Log::info("BLE", "lock_connected");
    net.syslog.deliver();

    // Then the configured server has one message with its octet count, without a timestamp
    TEST_ASSERT_EQUAL(1, net.receiver.batches.size());
    TEST_ASSERT_EQUAL_STRING("102 <134>1 - keyble-a1b2c3 esp32-keyble - - - "
                             "level=info area=BLE event=lock_connected uptime=12.345 seq=1",
                             net.receiver.batches[0].c_str());
    TEST_ASSERT_EQUAL(192, net.receiver.address.octets[0]);
    TEST_ASSERT_EQUAL(1, net.receiver.address.octets[3]);
    TEST_ASSERT_EQUAL(514, net.receiver.port);
    TEST_ASSERT_FALSE(net.receiver.isOpen);
}

void test_every_level_has_its_severity_at_facility_local0() {
    // Given
    SyslogOnFakeNetwork net(Log::Level::Debug);

    // When a line of every level that is sent is delivered
    Log::error("Boot", "restart");
    Log::warning("BLE", "link_lost");
    Log::info("WiFi", "joined");
    Log::debug("MQTT", "connecting");
    net.syslog.deliver();

    // Then facility 16 and the severities 3, 4, 6 and 7 give the priority
    const std::vector<std::string> messages = net.receiver.messagesOf(0);
    TEST_ASSERT_EQUAL(4, messages.size());
    TEST_ASSERT_EQUAL(0, messages.at(0).find("<131>1 "));
    TEST_ASSERT_EQUAL(0, messages.at(1).find("<132>1 "));
    TEST_ASSERT_EQUAL(0, messages.at(2).find("<134>1 "));
    TEST_ASSERT_EQUAL(0, messages.at(3).find("<135>1 "));
}

void test_only_lines_at_or_above_the_set_level_are_sent_and_numbered() {
    // Given
    struct {
        Log::Level level;
        int sent;
    } cases[] = {{Log::Level::Error, 1}, {Log::Level::Warning, 2}, {Log::Level::Info, 3}, {Log::Level::Debug, 4}};
    for (const auto &expected : cases) {
        SyslogOnFakeNetwork net(expected.level);

        // When a line of every level is logged, the least severe first
        Log::trace("Lock", "fragment_sent", {{"data", "00112233"}});
        Log::debug("MQTT", "connecting");
        Log::info("WiFi", "joined");
        Log::warning("BLE", "link_lost");
        Log::error("Boot", "restart");
        net.syslog.deliver();

        // Then only the levels from the set one up arrive, and the others used no number
        const std::vector<std::string> lines = net.receiver.linesOf(0);
        TEST_ASSERT_EQUAL(expected.sent, lines.size());
        TEST_ASSERT_TRUE(contains(lines.back(), "level=error"));
        TEST_ASSERT_EQUAL(expected.sent, seqOf(lines.back()));
    }
}

void test_trace_is_not_sent_even_when_the_client_is_set_to_trace() {
    // Given a client that was given the trace level past the settings check
    SyslogOnFakeNetwork net(Log::Level::Trace);

    // When raw lock data and a debug line are logged
    Log::trace("Lock", "fragment_sent", {{"data", "00112233"}});
    Log::debug("MQTT", "connecting");
    net.syslog.deliver();

    // Then only the debug line arrives
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    TEST_ASSERT_EQUAL(1, lines.size());
    TEST_ASSERT_TRUE(contains(lines.at(0), "level=debug"));
}

void test_lines_beyond_one_batch_follow_in_order_with_the_next_delivery() {
    // Given more lines than one batch holds
    SyslogOnFakeNetwork net;
    net.logLines(1, 50);

    // When they are delivered
    net.syslog.deliver();
    net.deliverAfter(SECOND_MS);
    net.deliverAfter(SECOND_MS);

    // Then every line arrived once and in order, and no batch is larger than 4 KB
    uint32_t next = 1;
    for (size_t batch = 0; batch < net.receiver.batches.size(); batch++) {
        TEST_ASSERT_LESS_OR_EQUAL(SYSLOG_BATCH_BYTES, net.receiver.batches[batch].size());
        for (const std::string &line : net.receiver.linesOf(batch))
            TEST_ASSERT_EQUAL(next++, seqOf(line));
    }
    TEST_ASSERT_EQUAL(51, next);
    TEST_ASSERT_EQUAL(2, net.receiver.batches.size()); // and nothing is sent when no line waits
}

void test_the_uptime_has_three_decimals_and_goes_on_when_the_clock_wraps() {
    // Given a line at 1.007 s and one after the 32 bit millisecond clock started again (49.7 days)
    SyslogOnFakeNetwork net;
    net.clock.advance(7);
    net.logLines(1, 1);
    net.clock.advance(UINT32_MAX);
    net.logLines(2, 2);

    // When they are delivered
    net.syslog.deliver();

    // Then the uptime did not start again
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    TEST_ASSERT_TRUE(contains(lines.at(0), " uptime=1.007 seq=1"));
    TEST_ASSERT_TRUE(contains(lines.at(1), " uptime=4294968.302 seq=2"));
}

void test_the_uptime_stays_right_when_no_line_is_logged_for_longer_than_the_clock_runs() {
    // Given an idle bridge that offers a delivery now and then, and the clock starts again meanwhile
    SyslogOnFakeNetwork net;
    const uint32_t halfOfTheClock = 1UL << 31;
    net.logLines(1, 1);
    net.deliverAfter(halfOfTheClock);
    net.deliverAfter(halfOfTheClock);

    // When the next line comes later in the second run of the clock than the last one in the first
    net.clock.advance(halfOfTheClock);
    net.logLines(2, 2);
    net.syslog.deliver();

    // Then its uptime counts the full first run: 1 second and 3 * 2^31 milliseconds
    TEST_ASSERT_TRUE(contains(net.receiver.linesOf(1).at(0), " uptime=6442451.944 seq=2"));
}

void test_appending_neither_sends_nor_logs() {
    // Given
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);

    // When a line is appended
    net.syslog.append(Log::Level::Info, "level=info area=Log event=test_line");

    // Then the network is not touched and nothing else is logged
    TEST_ASSERT_EQUAL(0, net.receiver.attemptTimes.size());
    TEST_ASSERT_EQUAL(0, net.lookup.started.size());
    TEST_ASSERT_EQUAL(0, net.serial.size());
}

void test_a_line_appended_while_a_batch_is_written_is_sent_next() {
    // Given a task that logs while the loop task writes a batch
    SyslogOnFakeNetwork net;
    net.logLines(1, 1);
    net.receiver.duringWrite = [&] { net.logLines(2, 2); };
    net.syslog.deliver();
    net.receiver.duringWrite = nullptr;

    // When the next delivery runs
    net.deliverAfter(SECOND_MS);

    // Then it has exactly the new line
    const std::vector<std::string> lines = net.receiver.linesOf(1);
    TEST_ASSERT_EQUAL(1, lines.size());
    TEST_ASSERT_TRUE(contains(lines.at(0), "n=2 "));
}

void test_overflow_drops_the_oldest_lines_and_sends_one_warning_with_their_number() {
    // Given more lines than the buffer holds
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_ADDRESS, SMALL_BUFFER_BYTES);
    net.logLines(1, 40);

    // When the rest is delivered
    net.syslog.deliver();

    // Then a warning comes first, in the place of the last dropped line
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    const uint32_t dropped = droppedCountOf(lines.at(0));
    TEST_ASSERT_GREATER_THAN(0, dropped);
    TEST_ASSERT_EQUAL(0, lines.at(0).find("level=warning area=Log event=lines_dropped count="));
    TEST_ASSERT_EQUAL(0, net.receiver.messagesOf(0)[0].find("<132>1 "));
    TEST_ASSERT_EQUAL(dropped, seqOf(lines.at(0)));

    // And the newest lines follow without a gap
    for (size_t i = 1; i < lines.size(); i++)
        TEST_ASSERT_EQUAL(dropped + i, seqOf(lines.at(i)));
    TEST_ASSERT_EQUAL(40, seqOf(lines.back()));

    // And the warning is not repeated once it has arrived
    net.logLines(41, 41);
    net.deliverAfter(SECOND_MS);
    TEST_ASSERT_EQUAL(1, net.receiver.linesOf(1).size());
}

void test_lines_evicted_while_their_batch_is_sent_are_not_lost() {
    // Given that 20 lines are more than fit, and that at most 5 of them have to go
    {
        SyslogOnFakeNetwork full(Log::Level::Info, SERVER_ADDRESS, SMALL_BUFFER_BYTES);
        full.logLines(1, 20);
        full.syslog.deliver();
        TEST_ASSERT_LESS_OR_EQUAL(5, droppedCountOf(full.receiver.linesOf(0).at(0)));
    }

    // And a batch of 5 lines, with a task that logs 15 more while it is written
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_ADDRESS, SMALL_BUFFER_BYTES);
    net.logLines(1, 5);
    net.receiver.duringWrite = [&] { net.logLines(6, 20); };
    net.syslog.deliver();
    net.receiver.duringWrite = nullptr;

    // When the next batch is delivered
    net.deliverAfter(SECOND_MS);

    // Then it has the 15 new lines and no warning
    const std::vector<std::string> lines = net.receiver.linesOf(1);
    TEST_ASSERT_EQUAL(15, lines.size());
    TEST_ASSERT_EQUAL(6, seqOf(lines.at(0)));
}

void test_lines_evicted_behind_a_batch_that_is_sent_are_counted() {
    // Given a batch of five lines, and a task that logs far more than fits while it is written
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_ADDRESS, SMALL_BUFFER_BYTES);
    net.logLines(1, 5);
    net.receiver.duringWrite = [&] { net.logLines(6, 60); };
    net.syslog.deliver();
    net.receiver.duringWrite = nullptr;

    // When the next batch is delivered
    net.deliverAfter(SECOND_MS);

    // Then the warning counts the lines after the delivered batch and before the first one kept
    const std::vector<std::string> lines = net.receiver.linesOf(1);
    TEST_ASSERT_EQUAL(seqOf(lines.at(1)) - 1 - 5, droppedCountOf(lines.at(0)));
    TEST_ASSERT_EQUAL(60, seqOf(lines.back()));
}

void test_at_level_error_a_loss_shows_only_as_a_gap_in_the_numbers() {
    // Given a client that sends errors only, and more of them than fit
    SyslogOnFakeNetwork net(Log::Level::Error, SERVER_ADDRESS, SMALL_BUFFER_BYTES);
    for (int n = 1; n <= 40; n++)
        Log::error("Log", "test_line", {{"n", n}});

    // When the rest is delivered
    net.syslog.deliver();

    // Then no warning is sent, and the first number is not 1
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    for (const std::string &line : lines)
        TEST_ASSERT_FALSE(contains(line, "lines_dropped"));
    TEST_ASSERT_GREATER_THAN(1, seqOf(lines.at(0)));
}

void test_a_line_is_cut_at_512_bytes() {
    // Given a line of exactly 512 bytes and one of 513 bytes
    SyslogOnFakeNetwork net;
    const std::string longest(512, 'a');
    net.syslog.append(Log::Level::Info, longest);
    net.syslog.append(Log::Level::Info, std::string(512, 'b') + "c");

    // When they are delivered
    net.syslog.deliver();

    // Then the first is complete, the second lost its end, and both have uptime and number
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    TEST_ASSERT_EQUAL_STRING((longest + " uptime=1.000 seq=1").c_str(), lines.at(0).c_str());
    TEST_ASSERT_EQUAL_STRING((std::string(512, 'b') + " uptime=1.000 seq=2").c_str(), lines.at(1).c_str());
}

void test_lines_stay_when_the_server_is_down_and_arrive_later_in_order() {
    // Given a server that is down while lines are logged
    SyslogOnFakeNetwork net;
    net.receiver.behavior = Behavior::RefusesConnection;
    net.logLines(1, 2);
    net.syslog.deliver();
    net.deliverAfter(5 * SECOND_MS);

    // When it is back at the next attempt
    net.receiver.behavior = Behavior::ReadsAndCloses;
    net.deliverAfter(10 * SECOND_MS);
    net.deliverAfter(SECOND_MS);

    // Then the lines arrive once, in order, with one line for each change
    const std::vector<std::string> first = net.receiver.linesOf(0);
    TEST_ASSERT_EQUAL(3, first.size());
    TEST_ASSERT_TRUE(contains(first.at(0), "n=1 "));
    TEST_ASSERT_TRUE(contains(first.at(1), "n=2 "));
    TEST_ASSERT_EQUAL(0, first.at(2).find("level=warning area=Log event=delivery_failed reason=connect_failed "));
    const std::vector<std::string> second = net.receiver.linesOf(1);
    TEST_ASSERT_EQUAL(1, second.size());
    TEST_ASSERT_EQUAL(0, second.at(0).find("level=info area=Log event=delivery_restored "));
    TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_failed"));
    TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_restored"));
}

void test_a_working_server_is_not_mentioned_in_the_log() {
    // Given
    SyslogOnFakeNetwork net;

    // When two deliveries work from the start
    net.logLines(1, 1);
    net.syslog.deliver();
    net.logLines(2, 2);
    net.deliverAfter(SECOND_MS);

    // Then no delivery line is written
    TEST_ASSERT_EQUAL(2, net.receiver.batches.size());
    TEST_ASSERT_EQUAL(0, net.serialLinesWith("event=delivery_"));
}

void test_a_delivery_that_is_not_confirmed_keeps_the_lines_and_names_the_reason() {
    // Given
    struct {
        Behavior behavior;
        const char *reason;
    } cases[] = {
        {Behavior::RefusesConnection, "reason=connect_failed"},
        {Behavior::NeverAnswers, "reason=connect_failed"},
        {Behavior::BreaksDuringWrite, "reason=write_failed"},
        {Behavior::ClosesFirst, "reason=not_confirmed"},
        {Behavior::NeverCloses, "reason=not_confirmed"},
    };
    for (const auto &expected : cases) {
        SyslogOnFakeNetwork net;
        net.logLines(1, 1);
        net.receiver.behavior = expected.behavior;

        // When the attempt fails and the next one works
        net.syslog.deliver();
        net.receiver.batches.clear();
        net.receiver.behavior = Behavior::ReadsAndCloses;
        net.deliverAfter(5 * SECOND_MS);

        // Then the line was kept, and the reason is logged
        TEST_ASSERT_TRUE(contains(net.receiver.linesOf(0).at(0), "n=1 "));
        TEST_ASSERT_EQUAL(1, net.serialLinesWith(expected.reason));
    }
}

void test_a_batch_is_written_three_times_without_confirmation_and_then_dropped_with_a_warning() {
    // Given a receiver that reads but never closes, and a line logged after the first try
    SyslogOnFakeNetwork net;
    net.receiver.behavior = Behavior::NeverCloses;
    net.logLines(1, 1);
    net.syslog.deliver();
    net.logLines(2, 2);
    net.deliverAfter(5 * SECOND_MS);
    net.deliverAfter(10 * SECOND_MS);

    // When the receiver closes as it should at the fourth attempt
    net.receiver.behavior = Behavior::ReadsAndCloses;
    net.deliverAfter(20 * SECOND_MS);

    // Then the first three attempts had the same single line
    TEST_ASSERT_EQUAL(4, net.receiver.batches.size());
    TEST_ASSERT_EQUAL(1, net.receiver.linesOf(0).size());
    TEST_ASSERT_EQUAL_STRING(net.receiver.batches[0].c_str(), net.receiver.batches[1].c_str());
    TEST_ASSERT_EQUAL_STRING(net.receiver.batches[0].c_str(), net.receiver.batches[2].c_str());

    // And the fourth reports it as dropped and goes on with the lines logged since
    const std::vector<std::string> lines = net.receiver.linesOf(3);
    TEST_ASSERT_EQUAL(3, lines.size());
    TEST_ASSERT_EQUAL(0, lines.at(0).find("level=warning area=Log event=lines_dropped count=1 "));
    TEST_ASSERT_TRUE(contains(lines.at(1), "event=delivery_failed reason=not_confirmed"));
    TEST_ASSERT_TRUE(contains(lines.at(2), "n=2 "));
}

void test_a_receiver_that_always_closes_too_early_does_not_block_newer_lines() {
    // Given a receiver that takes the whole batch and closes before the bridge has closed its side
    SyslogOnFakeNetwork net;
    net.receiver.behavior = Behavior::ClosesFirst;
    net.logLines(1, 1);
    for (int attempt = 1; attempt <= 3; attempt++)
        net.deliverAfter(60 * SECOND_MS);

    // When a newer line is logged and the next attempt runs
    net.logLines(2, 2);
    net.deliverAfter(60 * SECOND_MS);

    // Then the line was written three times, and the fourth batch reports it and has the newer one
    TEST_ASSERT_EQUAL(4, net.receiver.batches.size());
    TEST_ASSERT_EQUAL_STRING(net.receiver.batches[0].c_str(), net.receiver.batches[2].c_str());
    const std::vector<std::string> lines = net.receiver.linesOf(3);
    TEST_ASSERT_EQUAL(1, droppedCountOf(lines.at(0)));
    TEST_ASSERT_TRUE(contains(lines.back(), " n=2 "));
}

void test_attempts_that_never_wrote_the_batch_do_not_count_as_tries() {
    // Given two unconfirmed tries with several refused connections around them
    SyslogOnFakeNetwork net;
    net.logLines(1, 1);
    const Behavior attempts[] = {Behavior::RefusesConnection, Behavior::NeverCloses, Behavior::RefusesConnection,
                                 Behavior::BreaksDuringWrite, Behavior::NeverCloses, Behavior::RefusesConnection};
    for (Behavior behavior : attempts) {
        net.receiver.behavior = behavior;
        net.deliverAfter(60 * SECOND_MS);
    }
    net.receiver.batches.clear();

    // When the server works again
    net.receiver.behavior = Behavior::ReadsAndCloses;
    net.deliverAfter(60 * SECOND_MS);

    // Then the line is still there
    TEST_ASSERT_TRUE(contains(net.receiver.linesOf(0).at(0), "n=1 "));
}

void test_a_new_batch_has_three_tries_of_its_own_when_the_unconfirmed_one_was_evicted() {
    // Given a line that was written twice without confirmation and then made room for newer ones
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_ADDRESS, SMALL_BUFFER_BYTES);
    net.receiver.behavior = Behavior::NeverCloses;
    net.logLines(1, 1);
    net.syslog.deliver();
    net.deliverAfter(5 * SECOND_MS);
    net.logLines(2, 40);

    // When the newer lines are written twice without confirmation too, and then confirmed
    net.deliverAfter(10 * SECOND_MS);
    net.deliverAfter(20 * SECOND_MS);
    net.receiver.behavior = Behavior::ReadsAndCloses;
    net.deliverAfter(40 * SECOND_MS);

    // Then they were repeated as they were, not given up
    TEST_ASSERT_EQUAL(5, net.receiver.batches.size());
    TEST_ASSERT_EQUAL_STRING(net.receiver.batches[2].c_str(), net.receiver.batches[4].c_str());
}

void test_retries_wait_5_seconds_doubling_to_60_and_start_again_after_a_success() {
    // Given a server that is down
    SyslogOnFakeNetwork net;
    net.receiver.behavior = Behavior::RefusesConnection;
    net.logLines(1, 1);

    // When the bridge offers a delivery every second
    for (int second = 0; second < 200; second++)
        net.deliverAfter(SECOND_MS);

    // Then the attempts are 5, 10, 20, 40, 60 and 60 seconds apart, and the failure is logged once
    const uint32_t gaps[] = {5, 10, 20, 40, 60, 60};
    for (size_t i = 0; i < 6; i++)
        TEST_ASSERT_EQUAL(gaps[i] * SECOND_MS, net.receiver.attemptTimes.at(i + 1) - net.receiver.attemptTimes[i]);
    TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_failed"));

    // And when one delivery works and the next one fails, the wait is 5 seconds again
    net.receiver.behavior = Behavior::ReadsAndCloses;
    net.deliverAfter(60 * SECOND_MS);
    net.receiver.behavior = Behavior::RefusesConnection;
    net.receiver.attemptTimes.clear();
    for (int second = 0; second < 10; second++)
        net.deliverAfter(SECOND_MS);
    TEST_ASSERT_EQUAL(5 * SECOND_MS, net.receiver.attemptTimes.at(1) - net.receiver.attemptTimes.at(0));
}

void test_a_whole_attempt_takes_at_most_2_seconds() {
    // Given receivers that are slow in every step, that never answer and that never close
    struct {
        Behavior behavior;
        uint32_t stepMs;
        uint32_t longestMs;
    } cases[] = {
        {Behavior::ReadsAndCloses, 900, 2000},
        {Behavior::ReadsAndCloses, 1100, 1000}, // the connect has 1 second of it
        {Behavior::NeverAnswers, 0, 1000},
        {Behavior::NeverCloses, 0, 2000},
        {Behavior::NeverCloses, 900, 2000},
    };
    for (const auto &slow : cases) {
        SyslogOnFakeNetwork net;
        net.logLines(1, 1);
        net.receiver.behavior = slow.behavior;
        net.receiver.stepMs = slow.stepMs;
        const uint32_t start = net.clock.millis();

        // When one delivery runs
        net.syslog.deliver();

        // Then all steps together stay within the limit, and the connection is closed
        TEST_ASSERT_EQUAL(1, net.receiver.attemptTimes.size());
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(slow.longestMs, net.clock.millis() - start);
        TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_failed"));
        TEST_ASSERT_FALSE(net.receiver.isOpen);
    }
}

void test_a_close_counts_only_without_a_reset_right_behind_it() {
    // Given receivers that close at once, close at the end of the attempt, send something first, or never close
    struct {
        int dataReads;
        bool closes;
        int resetAfterMs;
        uint32_t leftMs;
        bool counts;
    } cases[] = {{0, true, ClosingReceiver::NEVER, 1000, true},
                 {2, true, ClosingReceiver::NEVER, 1000, true},
                 {0, true, 0, 1000, false},
                 {0, true, 20, 1000, false},
                 {0, true, ClosingReceiver::NEVER, 50, true},
                 {0, true, 10, 5, false}, // the reset would come after the end of the attempt
                 {0, false, ClosingReceiver::NEVER, 1000, false}};
    for (const auto &expected : cases) {
        ClosingReceiver receiver{expected.dataReads, expected.closes, expected.resetAfterMs, expected.leftMs};

        // When the bridge waits for the close
        const bool counts = receiver.confirms();

        // Then only a close without a reset is a confirmation, and the attempt does not get longer
        TEST_ASSERT_EQUAL_MESSAGE(expected.counts, counts, std::to_string(expected.resetAfterMs).c_str());
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(expected.leftMs, receiver.clock.millis() - receiver.closedAt);
    }
}

void test_a_receiver_that_closed_before_the_bridge_did_confirms_nothing() {
    // Given receivers that closed, or reset the connection, while the bridge still had its side open
    for (const int resetAfterMs : {-1, 0}) { // never, at once
        ClosingReceiver receiver{0, true, resetAfterMs, 1000};
        receiver.closesFirst = true;

        // When the bridge looks for a confirmation
        const bool counts = receiver.confirms();

        // Then there is none
        TEST_ASSERT_FALSE(counts);
    }
}

void test_an_ip_address_needs_no_lookup() {
    // Given a server given by address
    SyslogOnFakeNetwork net;

    // When WiFi joins and a line is delivered
    net.syslog.networkJoined();
    TEST_ASSERT_FALSE(net.syslog.waitsForAddress());
    net.logLines(1, 1);
    net.syslog.deliver();

    // Then the line arrived and no name was looked up
    TEST_ASSERT_EQUAL(1, net.receiver.batches.size());
    TEST_ASSERT_EQUAL(0, net.lookup.started.size());
}

void test_text_that_is_no_ip_address_is_looked_up_as_a_name() {
    // Given
    for (const std::string &host : {SERVER_NAME, std::string("192.0.2"), std::string("192.0.2.256"),
                                    std::string("192.0.2.1.example"), std::string("192..2.1")}) {
        SyslogOnFakeNetwork net(Log::Level::Info, host);

        // When WiFi joins
        net.syslog.networkJoined();

        // Then the whole text is looked up
        TEST_ASSERT_EQUAL(1, net.lookup.started.size());
        TEST_ASSERT_EQUAL_STRING(host.c_str(), net.lookup.started[0].c_str());
    }
}

void test_a_name_is_looked_up_without_waiting_and_its_address_is_used() {
    // Given a server given by name, and a line that waits
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.logLines(1, 1);
    const uint32_t start = net.clock.millis();

    // When WiFi joins and there is no answer yet
    net.syslog.networkJoined();
    TEST_ASSERT_TRUE(net.syslog.waitsForAddress());
    net.syslog.deliver();

    // Then nothing is tried and no time was spent
    TEST_ASSERT_EQUAL(0, net.receiver.attemptTimes.size());
    TEST_ASSERT_EQUAL(0, net.clock.millis() - start);

    // And with the answer the line goes to that address
    net.lookup.answerWith(FOUND_ADDRESS);
    TEST_ASSERT_FALSE(net.syslog.waitsForAddress());
    net.syslog.deliver();
    TEST_ASSERT_EQUAL(1, net.receiver.batches.size());
    TEST_ASSERT_EQUAL(198, net.receiver.address.octets[0]);
    TEST_ASSERT_EQUAL(7, net.receiver.address.octets[3]);
}

void test_the_address_is_kept_until_a_delivery_fails() {
    // Given a name whose address was found and used
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.syslog.networkJoined();
    net.lookup.answerWith(FOUND_ADDRESS);
    net.logLines(1, 1);
    net.syslog.deliver();

    // When the next delivery works, WiFi joins again and then a delivery fails
    net.logLines(2, 2);
    net.syslog.networkJoined();
    net.deliverAfter(SECOND_MS);
    TEST_ASSERT_EQUAL(2, net.receiver.batches.size());
    TEST_ASSERT_EQUAL(1, net.lookup.started.size());
    net.receiver.behavior = Behavior::RefusesConnection;
    net.logLines(3, 3);
    net.deliverAfter(SECOND_MS);

    // Then the name is looked up again for the next attempt, not before
    net.deliverAfter(4 * SECOND_MS);
    TEST_ASSERT_EQUAL(1, net.lookup.started.size());
    net.deliverAfter(SECOND_MS);
    TEST_ASSERT_EQUAL(2, net.lookup.started.size());
}

void test_no_answer_after_5_seconds_is_a_failed_attempt_and_a_late_answer_is_used() {
    // Given a lookup without an answer
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.logLines(1, 1);
    net.syslog.networkJoined();
    net.deliverAfter(4999);
    TEST_ASSERT_EQUAL(0, net.serialLinesWith("event=delivery_failed"));

    // When 5 seconds have passed
    net.deliverAfter(1);

    // Then that is a failed attempt, and the wait for the next one has begun
    TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_failed reason=lookup_timeout"));
    TEST_ASSERT_FALSE(net.syslog.waitsForAddress());

    // And an answer that comes late is used by the next attempt, without a second lookup
    net.lookup.answerWith(FOUND_ADDRESS);
    net.deliverAfter(4999);
    TEST_ASSERT_EQUAL(0, net.receiver.attemptTimes.size());
    net.deliverAfter(1);
    TEST_ASSERT_EQUAL(1, net.receiver.batches.size());
    TEST_ASSERT_EQUAL(1, net.lookup.started.size());
}

void test_only_one_lookup_runs_at_a_time() {
    // Given a name server that never answers
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.logLines(1, 1);
    net.syslog.networkJoined();

    // When the bridge offers a delivery every second for a minute and WiFi joins again
    for (int second = 0; second < 60; second++) {
        net.deliverAfter(SECOND_MS);
        if (second == 30)
            net.syslog.networkJoined();
    }

    // Then the first lookup is the only one
    TEST_ASSERT_EQUAL(1, net.lookup.started.size());

    // And once it ended without an address, a new one starts with the next attempt
    net.lookup.fail();
    net.deliverAfter(60 * SECOND_MS);
    TEST_ASSERT_EQUAL(2, net.lookup.started.size());
    TEST_ASSERT_EQUAL(0, net.lookup.startedWhileRunning);
}

void test_an_unknown_name_is_a_failed_attempt() {
    // Given a lookup that runs
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.logLines(1, 1);
    net.syslog.networkJoined();

    // When it ends without an address
    net.lookup.fail();
    net.syslog.deliver();

    // Then that is logged, and the name is tried again after 5 seconds
    TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_failed reason=lookup_failed"));
    TEST_ASSERT_EQUAL(1, net.lookup.started.size());
    net.deliverAfter(5 * SECOND_MS);
    TEST_ASSERT_EQUAL(2, net.lookup.started.size());
}

void test_a_lookup_that_cannot_be_started_is_a_failed_attempt() {
    // Given a network that does not take the lookup
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.lookup.refusesStart = true;
    net.logLines(1, 1);
    net.syslog.networkJoined();

    // When a delivery is due
    TEST_ASSERT_FALSE(net.syslog.waitsForAddress());
    net.syslog.deliver();

    // Then that is a failure, and after 5 seconds the lookup is started again and its answer used
    TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_failed reason=lookup_failed"));
    net.lookup.refusesStart = false;
    net.deliverAfter(5 * SECOND_MS);
    TEST_ASSERT_EQUAL(2, net.lookup.started.size());
    net.lookup.answerWith(FOUND_ADDRESS);
    net.deliverAfter(SECOND_MS);
    TEST_ASSERT_TRUE(contains(net.receiver.linesOf(0).at(0), " n=1 "));
}

void test_time_without_wifi_does_not_count_against_a_lookup() {
    // Given a lookup without an answer when a lock session switches WiFi off for 30 seconds
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.logLines(1, 1);
    net.syslog.networkJoined();
    net.clock.advance(30 * SECOND_MS);

    // When WiFi joins again
    net.syslog.networkJoined();

    // Then the lookup gets its full time again and is no failure yet
    TEST_ASSERT_TRUE(net.syslog.waitsForAddress());
    net.deliverAfter(4999);
    TEST_ASSERT_EQUAL(0, net.serialLinesWith("event=delivery_failed"));
    net.deliverAfter(1);
    TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_failed reason=lookup_timeout"));
}

void test_a_lookup_that_failed_without_wifi_starts_again_with_the_join() {
    // Given a lookup that ended without an address while a lock session had WiFi switched off
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.logLines(1, 1);
    net.syslog.networkJoined();
    net.clock.advance(30 * SECOND_MS);
    net.lookup.fail();

    // When WiFi joins again
    net.syslog.networkJoined();

    // Then the name is asked again, with its full time, and that was no failed attempt
    TEST_ASSERT_EQUAL(2, net.lookup.started.size());
    TEST_ASSERT_TRUE(net.syslog.waitsForAddress());
    net.deliverAfter(4999);
    TEST_ASSERT_EQUAL(0, net.serialLinesWith("event=delivery_failed"));
    net.lookup.answerWith(FOUND_ADDRESS);
    net.syslog.deliver();
    TEST_ASSERT_EQUAL(1, net.receiver.batches.size());
}

void test_a_delivery_starts_the_lookup_when_the_join_was_not_noticed() {
    // Given a name that nobody asked for yet
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.logLines(1, 1);

    // When a delivery is offered
    net.syslog.deliver();

    // Then the lookup starts
    TEST_ASSERT_EQUAL(1, net.lookup.started.size());
}

void test_a_lookup_that_is_still_silent_at_the_next_attempt_is_awaited_again() {
    // Given a lookup that was too late for one attempt
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.logLines(1, 1);
    net.syslog.networkJoined();
    net.deliverAfter(5 * SECOND_MS);

    // When the next attempt is due
    net.deliverAfter(5 * SECOND_MS);

    // Then it waits for the same lookup, for 5 seconds again
    TEST_ASSERT_TRUE(net.syslog.waitsForAddress());
    net.clock.advance(4999);
    TEST_ASSERT_TRUE(net.syslog.waitsForAddress());
    net.clock.advance(1);
    TEST_ASSERT_FALSE(net.syslog.waitsForAddress());
    TEST_ASSERT_EQUAL(1, net.lookup.started.size());
}

void test_an_unknown_name_is_still_reported_after_the_wait_for_its_address_saw_the_answer() {
    // Given a lookup that ended without an address while its answer was waited for
    SyslogOnFakeNetwork net(Log::Level::Info, SERVER_NAME);
    net.logLines(1, 1);
    net.syslog.networkJoined();
    net.lookup.fail();
    TEST_ASSERT_FALSE(net.syslog.waitsForAddress());

    // When a delivery is offered
    net.syslog.deliver();

    // Then the failure is logged
    TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_failed reason=lookup_failed"));
}

void test_a_level_that_is_not_allowed_fails_the_build_with_a_clear_message() {
    const std::string message = "SYSLOG_LEVEL must be error, warning, info or debug, in quotes";
    for (const char *level : {"trace", "verbose", "INFO", ""})
        TEST_ASSERT_TRUE_MESSAGE(
            contains(compileSettingsWith(std::string("-DSYSLOG_LEVEL='\"") + level + "\"'"), message), level);
}

void test_every_allowed_level_and_no_level_build() {
    TEST_ASSERT_EQUAL_STRING("", compileSettingsWith("").c_str());
    for (const char *level : {"error", "warning", "info", "debug"})
        TEST_ASSERT_EQUAL_STRING("", compileSettingsWith(std::string("-DSYSLOG_LEVEL='\"") + level + "\"'").c_str());
}

void test_an_empty_server_fails_the_build() {
    TEST_ASSERT_TRUE(contains(compileSettingsWith("-DSYSLOG_HOST='\"\"'"), "SYSLOG_HOST is empty"));
    TEST_ASSERT_EQUAL_STRING("", compileSettingsWith("-DSYSLOG_HOST='\"192.0.2.1\"'").c_str());
}

void test_every_level_name_stands_for_its_level() {
    TEST_ASSERT_TRUE(SyslogSettings::level("error") == Log::Level::Error);
    TEST_ASSERT_TRUE(SyslogSettings::level("warning") == Log::Level::Warning);
    TEST_ASSERT_TRUE(SyslogSettings::level("info") == Log::Level::Info);
    TEST_ASSERT_TRUE(SyslogSettings::level("debug") == Log::Level::Debug);
}

void test_a_name_that_breaks_the_message_header_fails_the_build() {
    const struct {
        const char *setting;
        size_t maxLength;
    } names[] = {{"SYSLOG_APP_NAME", 48}, {"SYSLOG_HOSTNAME", 255}};
    for (const auto &name : names) {
        const std::string message = std::string(name.setting) + " must be 1 to " + std::to_string(name.maxLength);
        const auto compileWith = [&](const std::string &value) {
            return compileSettingsWith(std::string("-D") + name.setting + "='\"" + value + "\"'");
        };
        // A space, a byte that is not ASCII, a control character, nothing, and one character too many
        for (const std::string &value : {std::string("front door"), std::string("t\xC3\xBCr"), std::string("a\\tb"),
                                         std::string(), std::string(name.maxLength + 1, 'a')})
            TEST_ASSERT_TRUE_MESSAGE(contains(compileWith(value), message), value.c_str());
        TEST_ASSERT_EQUAL_STRING("", compileWith("front-door.1").c_str());
        TEST_ASSERT_EQUAL_STRING("", compileWith(std::string(name.maxLength, 'a')).c_str());
    }
}

void test_the_settings_have_their_defaults() {
    TEST_ASSERT_EQUAL(514, SYSLOG_PORT);
    TEST_ASSERT_EQUAL_STRING("info", SYSLOG_LEVEL);
    TEST_ASSERT_EQUAL_STRING("esp32-keyble", SYSLOG_APP_NAME);
#ifdef SYSLOG_HOST
    TEST_FAIL_MESSAGE("a server is set by default");
#endif
}

void test_the_default_device_name_ends_with_the_last_three_bytes_of_the_mac_address() {
    const uint8_t mac[6] = {0x24, 0x6F, 0x28, 0x0A, 0xB1, 0xC2};
    TEST_ASSERT_EQUAL_STRING("keyble-0ab1c2", defaultDeviceName(mac).c_str());
}

void test_unsent_lines_are_sent_first_after_a_restart_and_the_numbers_go_on() {
    // Given three lines that were not sent before a crash at 100 seconds
    const Memory left = memoryAfter([](SyslogOnFakeNetwork &net) {
        net.clock.advance(99 * SECOND_MS);
        net.logLines(1, 3);
    });

    // When the bridge starts again and logs its first line
    SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
    Log::warning("Boot", "started", {{"reset_reason", "crash"}});
    net.syslog.deliver();

    // Then the old lines come first with their own uptime, the numbers go on, and the uptime starts again
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    TEST_ASSERT_EQUAL(4, lines.size());
    TEST_ASSERT_TRUE(contains(lines.at(0), " n=1 uptime=100.000 seq=1"));
    TEST_ASSERT_TRUE(contains(lines.at(1), " n=2 uptime=100.000 seq=2"));
    TEST_ASSERT_TRUE(contains(lines.at(2), " n=3 uptime=100.000 seq=3"));
    TEST_ASSERT_EQUAL_STRING("level=warning area=Boot event=started reset_reason=crash uptime=1.000 seq=4",
                             lines.at(3).c_str());
}

void test_lines_that_arrived_before_a_restart_are_neither_sent_again_nor_reported_as_dropped() {
    // Given two lines that arrived, three logged while they were sent, and a restart right after that
    const Memory left = memoryAfter([](SyslogOnFakeNetwork &net) {
        net.logLines(1, 2);
        net.receiver.duringWrite = [&net] { net.logLines(3, 5); };
        net.syslog.deliver();
    });

    // When the bridge starts again and delivers
    SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
    net.syslog.deliver();

    // Then exactly the three lines arrive
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    TEST_ASSERT_EQUAL(3, lines.size());
    TEST_ASSERT_TRUE(contains(lines.at(0), " n=3 "));
    TEST_ASSERT_EQUAL(3, seqOf(lines.at(0)));
    TEST_ASSERT_EQUAL(5, seqOf(lines.at(2)));
}

void test_after_a_power_on_the_buffer_is_empty_and_the_numbers_start_again() {
    // Given unsent lines that are still in memory, and a start after a power-on
    const Memory left = memoryAfter([](SyslogOnFakeNetwork &net) { net.logLines(1, 3); });
    Memory leftAfterPowerOn;
    {
        SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Drop);
        net.syslog.deliver();
        TEST_ASSERT_EQUAL(0, net.receiver.batches.size());
        leftAfterPowerOn = net.memory;
    }

    // When the bridge crashes before it logged a line, starts again and logs one
    SyslogOnFakeNetwork net(leftAfterPowerOn, LogBuffer::OldLines::Keep);
    net.logLines(4, 4);
    net.syslog.deliver();

    // Then the old lines did not come back, and the line has number 1
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    TEST_ASSERT_EQUAL(1, lines.size());
    TEST_ASSERT_TRUE(contains(lines.at(0), " n=4 uptime=1.000 seq=1"));
}

void test_an_append_that_a_crash_interrupts_leaves_the_lines_before_or_after_it() {
    // Given the memory of a full buffer after the oldest lines made room, and after the new line is complete
    Memory during;
    const Memory after = memoryAfter(
        [&](SyslogOnFakeNetwork &net) {
            net.logLines(1, 40);
            net.clock.whileReading = [&] { during = net.memory; };
            net.logLines(41, 41);
            net.clock.whileReading = nullptr;
        },
        SMALL_BUFFER_BYTES);

    // When the crash comes at any point of the writing: first the line behind the state, then the state
    for (size_t at = 0; at <= SMALL_BUFFER_BYTES; at++) {
        Memory left = during;
        std::copy(after.begin() + at, after.begin() + SMALL_BUFFER_BYTES, left.begin() + at);
        SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep, Log::Level::Info, SERVER_ADDRESS, SMALL_BUFFER_BYTES);
        net.syslog.deliver();

        // Then all lines are there, without or with the new one, and each is unchanged
        const std::vector<std::string> lines = net.receiver.linesOf(0);
        const uint32_t dropped = droppedCountOf(lines.at(0));
        const uint32_t last = seqOf(lines.back());
        TEST_ASSERT_TRUE(last == 41 || last == 40);
        TEST_ASSERT_TRUE(at > 0 || last == 41);
        TEST_ASSERT_TRUE(at < SMALL_BUFFER_BYTES || last == 40);
        TEST_ASSERT_EQUAL(last - dropped, lines.size() - 1);
        TEST_ASSERT_GREATER_THAN(10, lines.size());
        for (size_t i = 1; i < lines.size(); i++) {
            const std::string number = Log::decimal(dropped + i);
            TEST_ASSERT_EQUAL_STRING(("level=info area=Log event=test_line n=" + number + " uptime=1.000 seq=" + number).c_str(),
                                     lines.at(i).c_str());
        }
    }
}

void test_a_damaged_line_is_dropped_with_the_older_ones_and_the_newer_ones_arrive() {
    // Given five unsent lines, and one changed letter in the third
    Memory left = memoryAfter([](SyslogOnFakeNetwork &net) { net.logLines(1, 5); });
    *findLine(left, 3) ^= 0x01;

    // When the bridge starts again and delivers
    SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
    net.syslog.deliver();

    // Then the loss is counted and the lines after the damaged one are unchanged
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    TEST_ASSERT_EQUAL(3, lines.size());
    TEST_ASSERT_EQUAL(3, droppedCountOf(lines.at(0)));
    TEST_ASSERT_TRUE(contains(lines.at(1), " n=4 uptime=1.000 seq=4"));
    TEST_ASSERT_TRUE(contains(lines.at(2), " n=5 uptime=1.000 seq=5"));
}

void test_a_damaged_record_header_costs_lines_but_never_a_wrong_one_or_a_number() {
    const Memory intact = memoryAfter([](SyslogOnFakeNetwork &net) { net.logLines(1, 5); });
    for (size_t before = 1; before <= RECORD_HEADER_BYTES; before++) {
        // Given a changed byte somewhere in the header of the third line
        Memory left = intact;
        *(findLine(left, 3) - before) ^= 0xFF;

        // When the bridge starts again, logs a line and delivers
        SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
        net.logLines(6, 6);
        net.syslog.deliver();

        // Then the third line is gone with some others, they are counted, and the new line has the next number
        const std::vector<std::string> lines = net.receiver.linesOf(0);
        const uint32_t dropped = droppedCountOf(lines.at(0));
        TEST_ASSERT_TRUE(dropped >= 3 && dropped <= 5);
        TEST_ASSERT_EQUAL(6 - dropped, lines.size() - 1);
        for (size_t i = 1; i < lines.size(); i++) {
            const std::string number = Log::decimal(dropped + i);
            TEST_ASSERT_TRUE(contains(lines.at(i), " n=" + number + " uptime=1.000 seq=" + number));
        }
    }
}

void test_memory_without_a_valid_state_is_an_empty_start() {
    // Given memory that was never written, that holds no valid state in front of good lines, or that
    // comes from a build with a larger buffer
    Memory zeros, ones;
    zeros.fill(0);
    ones.fill(0xFF);
    Memory lostState = memoryAfter([](SyslogOnFakeNetwork &net) { net.logLines(1, 3); }, SMALL_BUFFER_BYTES);
    std::fill_n(lostState.begin(), 64, 0xAA);
    const Memory largerBuffer = memoryAfter([](SyslogOnFakeNetwork &net) { net.logLines(1, 60); });

    for (const Memory &left : {zeros, ones, lostState, largerBuffer}) {
        // When the bridge starts after a crash and logs a line
        SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep, Log::Level::Info, SERVER_ADDRESS, SMALL_BUFFER_BYTES);
        net.logLines(7, 7);
        net.syslog.deliver();

        // Then only that line arrives, with number 1
        const std::vector<std::string> lines = net.receiver.linesOf(0);
        TEST_ASSERT_EQUAL(1, lines.size());
        TEST_ASSERT_TRUE(contains(lines.at(0), " n=7 uptime=1.000 seq=1"));
    }
}

void test_memory_of_the_first_buffer_layout_is_an_empty_start() {
    // Given the valid state of a firmware with layout 1: no line waits, and the next number is 50
    std::array<uint32_t, 10> state = {1, 0, 0, 50, 50, 50, 0, 0, 1, 2166136261u};
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(state.data());
    for (size_t i = 0; i < 9 * sizeof(uint32_t); i++)
        state[9] = (state[9] ^ bytes[i]) * 16777619u; // its checksum
    Memory left;
    left.fill(0);
    std::copy_n(bytes, sizeof(state), left.begin() + sizeof(state)); // the second copy

    for (int copies = 1; copies <= 2; copies++) {
        // When the new firmware starts and logs a line
        SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
        net.logLines(7, 7);
        net.syslog.deliver();

        // Then that line has number 1, and nothing is reported as lost
        TEST_ASSERT_EQUAL(1, net.receiver.linesOf(0).size());
        TEST_ASSERT_EQUAL(1, seqOf(net.receiver.linesOf(0).at(0)));
        std::copy_n(bytes, sizeof(state), left.begin());
    }
}

void test_no_damage_stops_the_start_or_lets_a_changed_line_through() {
    // Given a full buffer, and random changes that are the same in every run
    const Memory intact = memoryAfter([](SyslogOnFakeNetwork &net) { net.logLines(1, 40); }, SMALL_BUFFER_BYTES);
    std::mt19937 random(34);
    for (int round = 0; round < 3000; round++) {
        Memory left = intact;
        const bool isNoise = round % 10 == 0;
        const size_t changes = isNoise ? SMALL_BUFFER_BYTES : 1 + random() % 8;
        for (size_t i = 0; i < changes; i++)
            left[isNoise ? i : random() % SMALL_BUFFER_BYTES] = static_cast<uint8_t>(random());

        // When the bridge starts after a crash, logs more than fits and delivers
        SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep, Log::Level::Info, SERVER_ADDRESS, SMALL_BUFFER_BYTES);
        net.syslog.deliver();
        net.logLines(101, 140);
        net.deliverAfter(SECOND_MS);

        // Then the newest line arrives, and every line is one that was logged
        TEST_ASSERT_TRUE(contains(net.receiver.linesOf(net.receiver.batches.size() - 1).back(), " n=140 "));
        for (size_t batch = 0; batch < net.receiver.batches.size(); batch++)
            for (const std::string &line : net.receiver.linesOf(batch)) {
                if (contains(line, "event=lines_dropped"))
                    continue;
                const std::string start = "level=info area=Log event=test_line n=";
                TEST_ASSERT_EQUAL(0, line.find(start));
                const unsigned long n = std::stoul(line.substr(start.size()));
                TEST_ASSERT_TRUE((n >= 1 && n <= 40 && n == seqOf(line)) || (n >= 101 && n <= 140));
            }
    }
}

void test_the_tries_of_an_unconfirmed_batch_go_on_after_a_restart() {
    // Given a line that was written once without confirmation before a restart
    const Memory left = memoryAfter([](SyslogOnFakeNetwork &net) {
        net.receiver.behavior = Behavior::NeverCloses;
        net.logLines(1, 1);
        net.syslog.deliver();
    });

    // When the next start logs a line, writes the batch twice more without confirmation, and then one is confirmed
    SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
    net.receiver.behavior = Behavior::NeverCloses;
    net.logLines(3, 3);
    net.syslog.deliver();
    net.deliverAfter(5 * SECOND_MS);
    net.receiver.behavior = Behavior::ReadsAndCloses;
    net.deliverAfter(10 * SECOND_MS);

    // Then both tries had only the old line
    TEST_ASSERT_EQUAL(3, net.receiver.batches.size());
    TEST_ASSERT_EQUAL(1, net.receiver.linesOf(0).size());
    TEST_ASSERT_TRUE(contains(net.receiver.linesOf(0).at(0), " n=1 "));
    TEST_ASSERT_EQUAL_STRING(net.receiver.batches[0].c_str(), net.receiver.batches[1].c_str());

    // And after three tries in total it is dropped, and the newer lines arrive
    const std::vector<std::string> lines = net.receiver.linesOf(2);
    TEST_ASSERT_EQUAL(1, droppedCountOf(lines.at(0)));
    TEST_ASSERT_TRUE(contains(lines.at(1), "event=delivery_failed reason=not_confirmed"));
    TEST_ASSERT_TRUE(contains(lines.at(2), " n=3 "));
}

void test_an_outage_that_ends_after_a_restart_is_reported_as_restored_once() {
    // Given a server that could not be reached before two restarts
    Memory left = memoryAfter([](SyslogOnFakeNetwork &net) {
        net.receiver.behavior = Behavior::RefusesConnection;
        net.logLines(1, 1);
        net.syslog.deliver();
    });
    left = SyslogOnFakeNetwork(left, LogBuffer::OldLines::Keep).memory;

    // When it works again after the restarts, and goes on working
    SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
    net.syslog.deliver();
    net.logLines(2, 2);
    net.deliverAfter(SECOND_MS);

    // Then the receiver has the failure, one recovery, and no more
    const std::vector<std::string> first = net.receiver.linesOf(0);
    TEST_ASSERT_TRUE(contains(first.at(1), "event=delivery_failed reason=connect_failed"));
    TEST_ASSERT_TRUE(contains(net.receiver.linesOf(1).at(0), "event=delivery_restored"));
    TEST_ASSERT_EQUAL(1, net.serialLinesWith("event=delivery_"));

    // And the next start knows that the outage is over
    SyslogOnFakeNetwork next(net.memory, LogBuffer::OldLines::Keep);
    next.logLines(3, 3);
    next.syslog.deliver();
    TEST_ASSERT_EQUAL(0, next.serialLinesWith("event=delivery_"));
}

void test_an_outage_that_goes_on_after_a_restart_is_not_reported_again() {
    // Given a server that cannot be reached, over three starts
    Memory left = memoryAfter([](SyslogOnFakeNetwork &net) {
        net.receiver.behavior = Behavior::RefusesConnection;
        net.logLines(1, 1);
        net.syslog.deliver();
    });
    for (int start = 1; start <= 2; start++) {
        SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
        net.receiver.behavior = Behavior::RefusesConnection;

        // When an attempt fails again
        net.syslog.deliver();
        TEST_ASSERT_EQUAL(1, net.receiver.attemptTimes.size());

        // Then that is no news
        TEST_ASSERT_EQUAL(0, net.serialLinesWith("event=delivery_failed"));
        left = net.memory;
    }
}

void test_after_a_power_on_an_outage_is_reported_anew() {
    // Given a server that could not be reached before the power was cut
    const Memory left = memoryAfter([](SyslogOnFakeNetwork &net) {
        net.receiver.behavior = Behavior::RefusesConnection;
        net.logLines(1, 1);
        net.syslog.deliver();
    });

    // When it works after the power-on, and when it does not
    SyslogOnFakeNetwork working(left, LogBuffer::OldLines::Drop);
    working.logLines(2, 2);
    working.syslog.deliver();
    TEST_ASSERT_EQUAL(0, working.serialLinesWith("event=delivery_"));

    SyslogOnFakeNetwork failing(left, LogBuffer::OldLines::Drop);
    failing.receiver.behavior = Behavior::RefusesConnection;
    failing.logLines(2, 2);
    failing.syslog.deliver();

    // Then the first has nothing to report, and the second has a new failure
    TEST_ASSERT_EQUAL(1, failing.serialLinesWith("event=delivery_failed"));
}

void test_a_batch_whose_sending_crashes_the_bridge_three_times_is_dropped() {
    // Given two lines, and three starts that each log a line and crash while the two lines are written
    Memory left = memoryAfter([](SyslogOnFakeNetwork &net) { net.logLines(1, 2); });
    for (int start = 1; start <= 3; start++) {
        SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
        net.receiver.duringWrite = [&] {
            net.logLines(10 + start, 10 + start);
            left = net.memory;
        };
        net.syslog.deliver();
        TEST_ASSERT_EQUAL(2, net.receiver.linesOf(0).size());
    }

    // When the bridge starts a fourth time
    SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
    net.syslog.deliver();

    // Then the two lines are not sent again but reported, and the lines of the three starts arrive
    const std::vector<std::string> lines = net.receiver.linesOf(0);
    TEST_ASSERT_EQUAL(4, lines.size());
    TEST_ASSERT_EQUAL(2, droppedCountOf(lines.at(0)));
    TEST_ASSERT_TRUE(contains(lines.at(1), " n=11 "));
    TEST_ASSERT_TRUE(contains(lines.at(3), " n=13 "));
}

void test_attempts_that_never_wrote_the_batch_do_not_count_over_restarts_either() {
    // Given a line, and four starts that cannot reach the server
    Memory left = memoryAfter([](SyslogOnFakeNetwork &net) { net.logLines(1, 1); });
    for (int start = 1; start <= 4; start++) {
        SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
        net.receiver.behavior = start % 2 == 0 ? Behavior::BreaksDuringWrite : Behavior::RefusesConnection;
        net.syslog.deliver();
        left = net.memory;
    }

    // When the server works again after the next start
    SyslogOnFakeNetwork net(left, LogBuffer::OldLines::Keep);
    net.syslog.deliver();

    // Then the line is still there
    TEST_ASSERT_TRUE(contains(net.receiver.linesOf(0).at(0), " n=1 "));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_log_line_arrives_as_a_counted_rfc5424_message);
    RUN_TEST(test_every_level_has_its_severity_at_facility_local0);
    RUN_TEST(test_only_lines_at_or_above_the_set_level_are_sent_and_numbered);
    RUN_TEST(test_trace_is_not_sent_even_when_the_client_is_set_to_trace);
    RUN_TEST(test_lines_beyond_one_batch_follow_in_order_with_the_next_delivery);
    RUN_TEST(test_the_uptime_has_three_decimals_and_goes_on_when_the_clock_wraps);
    RUN_TEST(test_the_uptime_stays_right_when_no_line_is_logged_for_longer_than_the_clock_runs);
    RUN_TEST(test_appending_neither_sends_nor_logs);
    RUN_TEST(test_a_line_appended_while_a_batch_is_written_is_sent_next);
    RUN_TEST(test_overflow_drops_the_oldest_lines_and_sends_one_warning_with_their_number);
    RUN_TEST(test_lines_evicted_while_their_batch_is_sent_are_not_lost);
    RUN_TEST(test_lines_evicted_behind_a_batch_that_is_sent_are_counted);
    RUN_TEST(test_at_level_error_a_loss_shows_only_as_a_gap_in_the_numbers);
    RUN_TEST(test_a_line_is_cut_at_512_bytes);
    RUN_TEST(test_lines_stay_when_the_server_is_down_and_arrive_later_in_order);
    RUN_TEST(test_a_working_server_is_not_mentioned_in_the_log);
    RUN_TEST(test_a_delivery_that_is_not_confirmed_keeps_the_lines_and_names_the_reason);
    RUN_TEST(test_a_batch_is_written_three_times_without_confirmation_and_then_dropped_with_a_warning);
    RUN_TEST(test_a_receiver_that_always_closes_too_early_does_not_block_newer_lines);
    RUN_TEST(test_attempts_that_never_wrote_the_batch_do_not_count_as_tries);
    RUN_TEST(test_a_new_batch_has_three_tries_of_its_own_when_the_unconfirmed_one_was_evicted);
    RUN_TEST(test_retries_wait_5_seconds_doubling_to_60_and_start_again_after_a_success);
    RUN_TEST(test_a_whole_attempt_takes_at_most_2_seconds);
    RUN_TEST(test_a_close_counts_only_without_a_reset_right_behind_it);
    RUN_TEST(test_a_receiver_that_closed_before_the_bridge_did_confirms_nothing);
    RUN_TEST(test_an_ip_address_needs_no_lookup);
    RUN_TEST(test_text_that_is_no_ip_address_is_looked_up_as_a_name);
    RUN_TEST(test_a_name_is_looked_up_without_waiting_and_its_address_is_used);
    RUN_TEST(test_the_address_is_kept_until_a_delivery_fails);
    RUN_TEST(test_no_answer_after_5_seconds_is_a_failed_attempt_and_a_late_answer_is_used);
    RUN_TEST(test_only_one_lookup_runs_at_a_time);
    RUN_TEST(test_an_unknown_name_is_a_failed_attempt);
    RUN_TEST(test_a_lookup_that_cannot_be_started_is_a_failed_attempt);
    RUN_TEST(test_time_without_wifi_does_not_count_against_a_lookup);
    RUN_TEST(test_a_lookup_that_failed_without_wifi_starts_again_with_the_join);
    RUN_TEST(test_a_delivery_starts_the_lookup_when_the_join_was_not_noticed);
    RUN_TEST(test_a_lookup_that_is_still_silent_at_the_next_attempt_is_awaited_again);
    RUN_TEST(test_an_unknown_name_is_still_reported_after_the_wait_for_its_address_saw_the_answer);
    RUN_TEST(test_a_level_that_is_not_allowed_fails_the_build_with_a_clear_message);
    RUN_TEST(test_every_allowed_level_and_no_level_build);
    RUN_TEST(test_an_empty_server_fails_the_build);
    RUN_TEST(test_every_level_name_stands_for_its_level);
    RUN_TEST(test_a_name_that_breaks_the_message_header_fails_the_build);
    RUN_TEST(test_the_settings_have_their_defaults);
    RUN_TEST(test_the_default_device_name_ends_with_the_last_three_bytes_of_the_mac_address);
    RUN_TEST(test_unsent_lines_are_sent_first_after_a_restart_and_the_numbers_go_on);
    RUN_TEST(test_lines_that_arrived_before_a_restart_are_neither_sent_again_nor_reported_as_dropped);
    RUN_TEST(test_after_a_power_on_the_buffer_is_empty_and_the_numbers_start_again);
    RUN_TEST(test_an_append_that_a_crash_interrupts_leaves_the_lines_before_or_after_it);
    RUN_TEST(test_a_damaged_line_is_dropped_with_the_older_ones_and_the_newer_ones_arrive);
    RUN_TEST(test_a_damaged_record_header_costs_lines_but_never_a_wrong_one_or_a_number);
    RUN_TEST(test_memory_without_a_valid_state_is_an_empty_start);
    RUN_TEST(test_memory_of_the_first_buffer_layout_is_an_empty_start);
    RUN_TEST(test_no_damage_stops_the_start_or_lets_a_changed_line_through);
    RUN_TEST(test_the_tries_of_an_unconfirmed_batch_go_on_after_a_restart);
    RUN_TEST(test_an_outage_that_ends_after_a_restart_is_reported_as_restored_once);
    RUN_TEST(test_an_outage_that_goes_on_after_a_restart_is_not_reported_again);
    RUN_TEST(test_after_a_power_on_an_outage_is_reported_anew);
    RUN_TEST(test_a_batch_whose_sending_crashes_the_bridge_three_times_is_dropped);
    RUN_TEST(test_attempts_that_never_wrote_the_batch_do_not_count_over_restarts_either);
    return UNITY_END();
}
