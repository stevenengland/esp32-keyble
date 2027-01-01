#include <cstdint>
#include <string>
#include <unity.h>
#include <vector>
#include "FakeClock.h"
#include "FakeSyslogNetwork.h"
#include "Log.h"
#include "Syslog.h"

namespace {
using Behavior = FakeSyslogConnection::Behavior;
const uint32_t SECOND_MS = 1000;
const std::string SERVER_ADDRESS = "192.0.2.1";
const std::string SERVER_NAME = "syslog.example";

// The syslog client on a fake network, wired to the log the way src/main.cpp does it.
struct SyslogOnFakeNetwork {
    FakeClock clock;
    FakeSyslogConnection receiver{clock};
    FakeHostLookup lookup;
    alignas(8) uint8_t memory[SYSLOG_BUFFER_BYTES];
    std::vector<std::string> serial; // every line, as on the serial port
    Syslog syslog;

    explicit SyslogOnFakeNetwork(Log::Level level = Log::Level::Info, const std::string &host = SERVER_ADDRESS,
                                 size_t memorySize = SYSLOG_BUFFER_BYTES)
        : syslog({host, 514, level, "esp32-keyble", "keyble-a1b2c3"}, memory, memorySize, clock, receiver, lookup) {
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

// Memory for about 17 test lines.
const size_t SMALL_BUFFER_BYTES = 1024;

// The value of count= in a lines_dropped line.
uint32_t droppedCountOf(const std::string &line) {
    const std::string name = " event=lines_dropped count=";
    const size_t at = line.find(name);
    TEST_ASSERT_TRUE_MESSAGE(at != std::string::npos, "no lines_dropped line");
    return std::stoul(line.substr(at + name.size()));
}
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
    return UNITY_END();
}
