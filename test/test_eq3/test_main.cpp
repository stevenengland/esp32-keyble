#include <functional>
#include <string>
#include <vector>
#include <unity.h>
#include "FakeClock.h"
#include "FakeSmartLock.h"
#include "Log.h"
#include "LogCapture.h"
#include "eQ3.h"

namespace {
const std::string LOCK_ADDRESS = "00:1a:22:aa:bb:cc";
const std::string USER_KEY = "00112233445566778899aabbccddeeff";
const unsigned char USER_ID = 1;

uint32_t nextRandom = 0;
uint32_t countingRandom() {
    return nextRandom++;
}

// Lets the lock worker and the BLE stack run until done() holds or time runs out.
void runUntil(eQ3 &keyble, FakeSmartLock &radio, FakeClock &clock, std::function<bool()> done, uint32_t maxMs = 120000) {
    for (uint32_t elapsed = 0; !done() && elapsed < maxMs; elapsed += 10) {
        keyble.poll();
        radio.deliverEvents();
        clock.advance(10);
    }
}
} // namespace

void setUp() {
    Log::setSink([](Log::Level, const std::string &) {});
    nextRandom = 0;
}

void tearDown() {}

void test_status_request_reports_the_lock_status() {
    // Given a locked lock in range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.lockStatus = FakeSmartLock::STATUS_LOCKED;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // Then the lock reports it is locked
    TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);
}

void test_status_request_records_the_signal_strength_of_the_lock() {
    // Given a lock in range with a weak signal
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.rssi = -91;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // Then the RSSI seen while scanning is kept
    TEST_ASSERT_EQUAL(-91, keyble.report().rssi);
}

void test_status_request_keeps_the_battery_flags() {
    // Given a lock in range with a low battery
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.battery = FakeSmartLock::BATTERY_LOW;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // Then the raw status data carries the low-battery flag
    TEST_ASSERT_EQUAL_HEX8(FakeSmartLock::BATTERY_LOW, (uint8_t) keyble.report().rawData[1]);
}

void test_report_pairs_the_status_with_the_raw_data_and_signal_of_the_same_answer() {
    // Given a locked lock with a good battery and a strong signal, whose status was read
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.rssi = -50;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });
    TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);

    // When the lock is unlocked, its battery runs low and the status is read again
    radio.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    radio.battery = FakeSmartLock::BATTERY_LOW;
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // Then the report shows the second answer as a whole
    LockReport report = keyble.report();
    TEST_ASSERT_EQUAL(UNLOCKED, report.status);
    TEST_ASSERT_EQUAL_HEX8(FakeSmartLock::BATTERY_LOW, (uint8_t) report.rawData[1]);
    TEST_ASSERT_EQUAL(-50, report.rssi);
}

void test_marking_the_lock_as_awaiting_an_answer_replaces_the_previous_status() {
    // Given a lock whose status is known
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status == LOCKED; });

    // When a new request is about to be sent
    keyble.markAwaitingAnswer();

    // Then the old status no longer passes for the answer
    TEST_ASSERT_EQUAL(LOCK_STATUS_AWAITING_ANSWER, keyble.report().status);
}

void test_giving_up_on_an_unanswered_request_reports_a_timeout() {
    // Given a request the lock has not answered
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the caller gives up waiting
    LockReport outcome = keyble.markAnswerTimedOut(keyble.report());

    // Then the outcome and the later reports say so
    TEST_ASSERT_EQUAL(LOCK_STATUS_TIMED_OUT, outcome.status);
    TEST_ASSERT_EQUAL(LOCK_STATUS_TIMED_OUT, keyble.report().status);
}

void test_giving_up_does_not_overwrite_an_answer_that_has_arrived() {
    // Given a request the lock has answered
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // When the caller gives up waiting after all, with a snapshot from before the answer
    LockReport outcome = keyble.markAnswerTimedOut(LockReport());

    // Then the outcome is the lock's answer, which stays
    TEST_ASSERT_EQUAL(LOCKED, outcome.status);
    TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);
}

void test_unlock_command_unlocks_the_lock_and_reports_it() {
    // Given a locked lock in range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.lockStatus = FakeSmartLock::STATUS_LOCKED;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When it is told to unlock
    keyble.unlock();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // Then the lock accepted the command and the new state is reported
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_UNLOCKED, radio.lockStatus);
    TEST_ASSERT_EQUAL(UNLOCKED, keyble.report().status);
}

void test_open_command_opens_the_lock_and_reports_it() {
    // Given a locked lock in range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When it is told to open
    keyble.open();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // Then the lock opened and the new state is reported
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_OPEN, radio.lockStatus);
    TEST_ASSERT_EQUAL(OPENED, keyble.report().status);
}

void test_reply_with_a_wrong_authentication_value_is_ignored() {
    // Given a lock whose replies fail authentication
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.corruptReplyAuth = true;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; }, 10000);

    // Then no status is taken from the reply
    TEST_ASSERT_EQUAL(LOCK_STATUS_AWAITING_ANSWER, keyble.report().status);
}

void test_multi_fragment_reply_is_acknowledged_with_a_well_formed_fragment() {
    // Given a lock that answers a status request in two fragments and waits for the acknowledgement in between
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.statusReplyFragments = 2;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; }, 10000);

    // Then the lock received one 16-byte acknowledgement of the first fragment
    const std::string ackOfFirstFragment("\x80\x00\x81", 3);
    TEST_ASSERT_EQUAL(1, radio.fragmentAcks.size());
    TEST_ASSERT_EQUAL(16, radio.fragmentAcks[0].size());
    TEST_ASSERT_EQUAL_STRING(string_to_hex(ackOfFirstFragment + std::string(13, '\0')).c_str(),
                             string_to_hex(radio.fragmentAcks[0]).c_str());
}

void test_multi_fragment_reply_is_assembled_and_reports_the_status() {
    // Given a lock that answers a status request in two fragments and waits for the acknowledgement in between
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.statusReplyFragments = 2;
    radio.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; }, 10000);

    // Then the status from the assembled reply is reported
    TEST_ASSERT_EQUAL(UNLOCKED, keyble.report().status);
}

void test_three_fragment_reply_is_acknowledged_fragment_by_fragment() {
    // Given a lock that answers a status request in three fragments and waits for each acknowledgement
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.statusReplyFragments = 3;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; }, 10000);

    // Then the first two fragments were acknowledged and the lock status is reported
    TEST_ASSERT_EQUAL(2, radio.fragmentAcks.size());
    TEST_ASSERT_EQUAL_HEX8(0x82, (uint8_t) radio.fragmentAcks[0][2]);
    TEST_ASSERT_EQUAL_HEX8(0x01, (uint8_t) radio.fragmentAcks[1][2]);
    TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);
}

void test_multi_fragment_request_is_received_complete_by_the_lock() {
    // Given a lock that acknowledges each fragment of a request except the last
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    const std::string cardKey = "ffeeddccbbaa99887766554433221100";

    // When the 30-byte pairing request is sent in two fragments
    keyble.pairingRequest(cardKey);
    runUntil(keyble, radio, clock, [&] { return radio.receivedMessages.size() >= 2; }, 10000);

    // Then the lock received the complete pairing request after the connection request
    TEST_ASSERT_EQUAL(2, radio.receivedMessages.size());
    const std::string &pairing = radio.receivedMessages[1];
    TEST_ASSERT_EQUAL_HEX8(0x04, (uint8_t) pairing[0]);
    TEST_ASSERT_EQUAL_HEX8(USER_ID, (uint8_t) pairing[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00, (uint8_t) pairing[24]); // security counter, in the second fragment
    TEST_ASSERT_EQUAL_HEX8(0x01, (uint8_t) pairing[25]);
    TEST_ASSERT_EQUAL(30, pairing.size());
}

void test_pairing_request_is_not_written_again_once_the_lock_answered_it() {
    // Given a lock that answers a pairing request with ANSWER_WITH_SECURITY
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);

    // When the pairing request is sent and the client keeps running well past the resend time
    keyble.pairingRequest("ffeeddccbbaa99887766554433221100");
    runUntil(keyble, radio, clock, [] { return false; }, 15000);

    // Then the lock received the connection request and the pairing request once each
    TEST_ASSERT_EQUAL(2, radio.receivedMessages.size());
}

void test_disconnect_closes_the_connection() {
    // Given a connected lock that answered a status request
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // When the connection is closed and the worker runs again
    keyble.disconnect();
    radio.deliverEvents();
    keyble.poll();

    // Then the client is disconnected
    TEST_ASSERT_EQUAL(DISCONNECTED, keyble.state.connectionState);
}

void test_disconnect_reported_by_the_ble_stack_is_only_acted_on_at_the_next_poll() {
    // Given a connected lock that answered a status request
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });
    ConnectionState before = keyble.state.connectionState;

    // When the BLE stack's task reports the lost link
    keyble.disconnect();
    radio.deliverEvents();

    // Then the queues stay with the worker until its next poll
    TEST_ASSERT_EQUAL(before, keyble.state.connectionState);
    keyble.poll();
    TEST_ASSERT_EQUAL(DISCONNECTED, keyble.state.connectionState);
}

void test_scan_is_stopped_the_moment_the_lock_is_heard() {
    // Given a scan for a lock in range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.updateInfo();
    TEST_ASSERT_TRUE(radio.isScanning());

    // When the BLE stack reports the lock's advertisement
    radio.deliverEvents();

    // Then the scan is stopped right there, not on the worker's next poll
    TEST_ASSERT_FALSE(radio.isScanning());
}

void test_fragment_the_lock_never_received_is_written_again_after_5_seconds() {
    // Given a lock that loses the first write of the client
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.writesToLose = 1;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested and the lock stays silent
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; }, 20000);

    // Then the lost fragment is written again and the request succeeds
    TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);
    TEST_ASSERT_TRUE(radio.received.size() >= 2);
    TEST_ASSERT_EQUAL_STRING(radio.received[0].c_str(), radio.received[1].c_str());
}

void test_fragment_is_not_written_again_before_5_seconds_pass() {
    // Given a lock that loses the first write of the client
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.writesToLose = 1;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.updateInfo();

    // When the lock stays silent for just under 5 seconds
    runUntil(keyble, radio, clock, [] { return false; }, 4900);

    // Then the fragment was written only once
    TEST_ASSERT_EQUAL(1, radio.received.size());
}

void test_fragment_is_written_again_until_the_lock_answers() {
    // Given a lock that loses the first three writes of the client
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.writesToLose = 3;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; }, 30000);

    // Then the fragment is resent until the lock answers and the request succeeds
    TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);
}

void test_advertisement_arriving_after_the_session_ended_is_ignored() {
    // Given a scan whose advertisement is still on its way when the session ends
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.updateInfo();
    keyble.endSession();

    // When the stale advertisement is delivered and the worker keeps polling
    radio.deliverEvents();
    runUntil(keyble, radio, clock, [] { return false; }, 1000);

    // Then the lock is neither connected to nor driven
    TEST_ASSERT_EQUAL(DISCONNECTED, keyble.state.connectionState);
    TEST_ASSERT_EQUAL(0, radio.connectAttempts);
}

void test_closing_the_link_at_the_end_of_a_session_is_routine() {
    // Given a lock that answered a status request and is still connected
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });
    LogCapture log;

    // When the session ends
    keyble.endSession();

    // Then the end of the link is logged at info, as closed
    TEST_ASSERT_TRUE(log.contains("level=info area=BLE event=link_closed reason=534 hci=0x16"));
    TEST_ASSERT_FALSE(log.contains("event=link_lost"));
}

void test_a_link_end_is_routine_only_for_an_expected_close_by_this_side() {
    // Given ways a link can end, as NimBLE numbers them (0x200 + HCI code)
    struct {
        int reason;
        bool closedAtSessionEnd;
        const char *line;
    } cases[] = {
        {0x216, true, "level=info area=BLE event=link_closed reason=534 hci=0x16 cause=\"local host terminated\""},
        {0x216, false, "level=warning area=BLE event=link_lost reason=534 hci=0x16 cause=\"local host terminated\""},
        {0x208, true, "level=warning area=BLE event=link_lost reason=520 hci=0x08 cause=\"connection timeout\""},
        {0x213, false,
         "level=warning area=BLE event=link_lost reason=531 hci=0x13 cause=\"remote user terminated\""},
        {13, true, "level=warning area=BLE event=link_lost reason=13"},
    };
    for (const auto &expected : cases) {
        LogCapture log;

        // When the end of the link is logged
        logLinkDown(expected.reason, expected.closedAtSessionEnd);

        // Then one line tells whether it was expected
        TEST_ASSERT_EQUAL(1, log.entries.size());
        TEST_ASSERT_EQUAL_STRING(expected.line, log.entries[0].line.c_str());
    }
}

void test_refused_scan_is_not_logged_as_started_after_its_error() {
    // Given a Bluetooth stack that refuses to start a scan
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.scanStarts = false;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    LogCapture log;

    // When a status request needs the lock
    keyble.updateInfo();

    // Then the error follows the scan it belongs to, so the log does not read as recovered
    std::string scanLines;
    for (const LogCapture::Entry &entry : log.entries)
        if (entry.line.find("event=scan_") != std::string::npos)
            scanLines += entry.line + "\n";
    TEST_ASSERT_EQUAL_STRING("level=info area=BLE event=scan_started address=00:1a:22:aa:bb:cc\n"
                             "level=error area=BLE event=scan_start_failed\n",
                             scanLines.c_str());
}

void test_scan_that_misses_the_lock_is_logged_with_the_devices_seen() {
    // Given a lock that is not advertising while three other devices are
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.inRange = false;
    radio.otherDevices = {"aa:aa:aa:aa:aa:01", "aa:aa:aa:aa:aa:02", "aa:aa:aa:aa:aa:03"};
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    LogCapture log;

    // When the first scan runs to its end
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return log.contains("event=lock_not_found"); }, 30000);

    // Then the log says the lock was not found and how many other devices were heard
    TEST_ASSERT_TRUE(log.contains("level=warning area=BLE event=lock_not_found other_devices=3"));
}

void test_scan_that_hears_nothing_is_logged_as_a_silent_radio() {
    // Given a lock that is out of range and no other device around
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.inRange = false;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    LogCapture log;

    // When the first scan runs to its end
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return log.contains("event=lock_not_found"); }, 30000);

    // Then the log shows that no device at all was heard
    TEST_ASSERT_TRUE(log.contains("level=warning area=BLE event=lock_not_found other_devices=0"));
}

void test_scan_is_started_again_while_the_lock_is_not_found() {
    // Given a lock that is out of range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.inRange = false;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);

    // When the command stays pending for more than two scan durations
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return false; }, 60000);

    // Then the lock is still being looked for
    TEST_ASSERT_GREATER_OR_EQUAL(3, radio.scans);
}

void test_command_completes_when_the_lock_shows_up_after_a_missed_scan() {
    // Given a lock that is out of range for the first scan
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.inRange = false;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    LogCapture log;
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return log.contains("event=lock_not_found"); }, 30000);

    // When the lock comes into range
    radio.inRange = true;
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; }, 60000);

    // Then the pending status request is answered
    TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);
}

void test_finding_the_lock_is_not_reported_as_a_missed_scan() {
    // Given a lock in range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    LogCapture log;
    keyble.markAwaitingAnswer();

    // When a status request runs past the length of a scan
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return false; }, 30000);

    // Then no scan is reported as missed and none is started again
    TEST_ASSERT_FALSE(log.contains("event=lock_not_found"));
    TEST_ASSERT_TRUE(log.contains("event=lock_found"));
    TEST_ASSERT_EQUAL(1, radio.scans);
}

void test_failed_channel_discovery_drops_the_connection_without_talking_to_the_lock() {
    // Given a lock in range whose service discovery fails
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.channelOpens = false;
    LogCapture log;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When a status is requested and the connection attempt runs
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [] { return false; }, 10000);

    // Then the link is dropped, the failure is logged and the queued request never reaches the lock
    TEST_ASSERT_EQUAL(1, radio.channelAttempts);
    TEST_ASSERT_FALSE(radio.isConnected());
    TEST_ASSERT_EQUAL(DISCONNECTED, keyble.state.connectionState);
    TEST_ASSERT_TRUE(radio.received.empty());
    TEST_ASSERT_EQUAL(LOCK_STATUS_AWAITING_ANSWER, keyble.report().status);
    TEST_ASSERT_TRUE(log.contains("level=warning area=BLE event=channel_open_failed"));
    // and dropping the link for that is no routine close
    TEST_ASSERT_TRUE(log.contains("level=warning area=BLE event=link_lost reason=534 hci=0x16"));
    TEST_ASSERT_FALSE(log.contains("event=link_closed"));
}

void test_lock_can_be_used_again_after_a_failed_channel_discovery() {
    // Given a failed attempt because service discovery failed
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.channelOpens = false;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [] { return false; }, 10000);

    // When discovery works again and a status is requested
    radio.channelOpens = true;
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // Then the lock answers
    TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);
}

namespace {
int timesWritten(const FakeSmartLock &radio, const std::string &fragment) {
    int times = 0;
    for (const std::string &written : radio.received)
        if (written == fragment)
            times++;
    return times;
}

// The fragment of the first status request (0x82) the lock received; empty if none yet.
std::string firstStatusRequestFragment(const FakeSmartLock &radio) {
    for (const std::string &written : radio.received)
        if ((uint8_t) written[1] == 0x82)
            return written;
    return "";
}
} // namespace

void test_unsolicited_status_change_does_not_drop_the_unanswered_status_request() {
    // Given a lock that loses its answer to the first status request
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.statusInfoAnswersToLose = 1;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return !firstStatusRequestFragment(radio).empty(); });

    // When the lock announces a status change on its own while the request is unanswered
    radio.announceStatusChange();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; }, 20000);

    // Then the request was not dropped: it is written again and its answer reports the status
    TEST_ASSERT_EQUAL(2, timesWritten(radio, firstStatusRequestFragment(radio)));
    TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);
}

void test_second_status_change_after_a_command_does_not_drop_the_status_request_it_follows() {
    // Given a lock that loses its answer to the first status request, which the
    // status change after a command triggers
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.statusInfoAnswersToLose = 1;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();
    keyble.unlock();
    runUntil(keyble, radio, clock, [&] { return !firstStatusRequestFragment(radio).empty(); });

    // When the lock announces another status change while that status request is unanswered
    radio.announceStatusChange();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; }, 20000);

    // Then the status request was not dropped: it is written again and its answer reports the new state
    TEST_ASSERT_EQUAL(2, timesWritten(radio, firstStatusRequestFragment(radio)));
    TEST_ASSERT_EQUAL(UNLOCKED, keyble.report().status);
}

void test_raw_lock_data_is_logged_at_trace_only() {
    // Given a lock in range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    LogCapture log;
    keyble.markAwaitingAnswer();

    // When its status is read
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

    // Then every frame, the decrypted answer and its authentication value are in the trace lines only
    TEST_ASSERT_FALSE(radio.received.empty());
    TEST_ASSERT_FALSE(radio.sent.empty());
    std::vector<std::string> rawData;
    for (const std::string &frame : radio.received)
        rawData.push_back(string_to_hex(frame));
    for (const std::string &frame : radio.sent)
        rawData.push_back(string_to_hex(frame));
    rawData.push_back(string_to_hex(keyble.report().rawData));
    rawData.push_back("auth_value=" + string_to_hex(radio.sent.back().substr(12, 4)));
    for (const std::string &hex : rawData) {
        TEST_ASSERT_TRUE_MESSAGE(log.contains(hex), hex.c_str());
        for (const LogCapture::Entry &entry : log.entries)
            if (entry.line.find(hex) != std::string::npos)
                TEST_ASSERT_TRUE_MESSAGE(entry.level == Log::Level::Trace, entry.line.c_str());
    }
}

void test_a_repeated_security_counter_is_a_warning_without_the_numbers() {
    // Given a lock whose answers do not count up
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.repeatSecurityCounter = true;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    LogCapture log;
    keyble.markAwaitingAnswer();

    // When its status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return log.contains("event=message_rejected"); }, 10000);

    // Then the warning names the cause, and the numbers are at trace
    TEST_ASSERT_TRUE(log.contains("level=warning area=Lock event=message_rejected reason=wrong_security_counter"));
    TEST_ASSERT_TRUE(log.contains("level=trace area=Lock event=security_counter received=0 last=0"));
    for (const LogCapture::Entry &entry : log.entries)
        if (entry.line.find("event=message_rejected") != std::string::npos)
            TEST_ASSERT_EQUAL_STRING(
                "level=warning area=Lock event=message_rejected reason=wrong_security_counter", entry.line.c_str());
    TEST_ASSERT_EQUAL(LOCK_STATUS_AWAITING_ANSWER, keyble.report().status);
}

void test_an_answer_with_a_wrong_authentication_value_is_logged_as_an_error() {
    // Given a lock whose replies fail authentication
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.corruptReplyAuth = true;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    LogCapture log;

    // When its status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return log.contains("event=message_rejected"); }, 10000);

    // Then the error names the cause
    TEST_ASSERT_TRUE(log.contains("level=error area=Lock event=message_rejected reason=wrong_auth_value"));
}

void test_a_new_request_forgets_the_battery_and_the_signal_of_the_last_one() {
    // Given a lock that has answered a request
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });
    TEST_ASSERT_TRUE(keyble.report().rssiMeasured);
    TEST_ASSERT_FALSE(keyble.report().rawData.empty());
    keyble.endSession();

    // When the next request is about to be sent
    keyble.markAwaitingAnswer();

    // Then neither value passes for a new one
    TEST_ASSERT_FALSE(keyble.report().rssiMeasured);
    TEST_ASSERT_TRUE(keyble.report().rawData.empty());
}

void test_a_lock_that_is_heard_but_does_not_answer_has_a_signal_and_no_battery() {
    // Given a lock that advertises but refuses connections
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY, &clock);
    radio.acceptsConnections = false;
    radio.rssi = -91;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.markAwaitingAnswer();

    // When the status is requested and the caller gives up
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [] { return false; }, 10000);
    const LockReport outcome = keyble.markAnswerTimedOut(keyble.report());

    // Then only the signal was measured
    TEST_ASSERT_TRUE(outcome.rssiMeasured);
    TEST_ASSERT_EQUAL(-91, outcome.rssi);
    TEST_ASSERT_TRUE(outcome.rawData.empty());
}

// The worker holds the state of eQ3 for a whole call of the Bluetooth stack. This lock lets the bridge end
// the session in the middle of the nth such call, which is too late for endSession() to get the state.
struct LockWithLongCalls : FakeSmartLock {
    using FakeSmartLock::FakeSmartLock;
    std::function<void()> duringCall;
    int callsUntilThen = 0;

    void call() {
        if (--callsUntilThen == 0)
            duringCall();
    }
    bool connect(const std::string &target) override {
        call();
        return FakeSmartLock::connect(target);
    }
    bool openLockChannel() override {
        call();
        return FakeSmartLock::openLockChannel();
    }
    void write(const std::string &fragment) override {
        call();
        FakeSmartLock::write(fragment);
    }
};

void test_a_movement_is_forgotten_when_its_session_ends_during_a_long_bluetooth_call() {
    enum Call { CONNECT = 1, FAILED_CONNECT, OPEN_CHANNEL, NONCE_REQUEST, MOVEMENT_REQUEST };
    void (eQ3::*const movements[])() = {&eQ3::unlock, &eQ3::lock, &eQ3::open};
    for (auto movement : movements) {
        for (Call call : {CONNECT, FAILED_CONNECT, OPEN_CHANNEL, NONCE_REQUEST, MOVEMENT_REQUEST}) {
            // Given a movement whose session ends while the worker is in this call
            FakeClock clock;
            LogCapture log;
            LockWithLongCalls radio(LOCK_ADDRESS, USER_KEY, &clock);
            eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
            bool ended = false;
            radio.callsUntilThen = call < OPEN_CHANNEL ? 1 : call - 1;
            radio.duringCall = [&] {
                radio.acceptsConnections = call != FAILED_CONNECT;
                radio.writesToLose = call == MOVEMENT_REQUEST ? 1 : 0;
                keyble.endSession();
                ended = true;
            };
            (keyble.*movement)();
            runUntil(keyble, radio, clock, [&] { return ended; });
            TEST_ASSERT_EQUAL(1, log.count("event=mutex_timeout skipped=end_session"));

            // When the worker goes on, and the status is requested 10 seconds later
            radio.acceptsConnections = true;
            runUntil(keyble, radio, clock, [] { return false; }, 10000);
            keyble.markAwaitingAnswer();
            keyble.updateInfo();
            runUntil(keyble, radio, clock, [&] { return keyble.report().status != LOCK_STATUS_AWAITING_ANSWER; });

            // Then the lock answers that request and has never got the movement
            TEST_ASSERT_EQUAL(LOCKED, keyble.report().status);
            for (const std::string &message : radio.receivedMessages)
                TEST_ASSERT_NOT_EQUAL(0x87, static_cast<uint8_t>(message[0]));
        }
    }
}

void test_a_movement_is_not_written_behind_an_acknowledgement_that_outlasts_its_session() {
    // Given a movement that waits to be written behind the acknowledgement of a long message from the lock
    FakeClock clock;
    LogCapture log;
    LockWithLongCalls radio(LOCK_ADDRESS, USER_KEY, &clock);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble.unlock();
    runUntil(keyble, radio, clock, [&] { return log.count("event=nonces_exchanged") > 0; });
    keyble.onNotify(std::string("\x81\x05", 2) + std::string(14, '\0')); // the first of two fragments

    // When the session ends while the worker writes that acknowledgement
    bool ended = false;
    radio.callsUntilThen = 1;
    radio.duringCall = [&] {
        keyble.endSession();
        ended = true;
    };
    runUntil(keyble, radio, clock, [&] { return ended; });

    // Then the movement never reaches the lock
    runUntil(keyble, radio, clock, [] { return false; }, 10000);
    TEST_ASSERT_EQUAL(1, log.count("event=mutex_timeout skipped=end_session"));
    TEST_ASSERT_EQUAL(LOCKED, radio.lockStatus);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_status_request_reports_the_lock_status);
    RUN_TEST(test_status_request_records_the_signal_strength_of_the_lock);
    RUN_TEST(test_status_request_keeps_the_battery_flags);
    RUN_TEST(test_report_pairs_the_status_with_the_raw_data_and_signal_of_the_same_answer);
    RUN_TEST(test_marking_the_lock_as_awaiting_an_answer_replaces_the_previous_status);
    RUN_TEST(test_giving_up_on_an_unanswered_request_reports_a_timeout);
    RUN_TEST(test_giving_up_does_not_overwrite_an_answer_that_has_arrived);
    RUN_TEST(test_unlock_command_unlocks_the_lock_and_reports_it);
    RUN_TEST(test_open_command_opens_the_lock_and_reports_it);
    RUN_TEST(test_reply_with_a_wrong_authentication_value_is_ignored);
    RUN_TEST(test_multi_fragment_reply_is_acknowledged_with_a_well_formed_fragment);
    RUN_TEST(test_multi_fragment_reply_is_assembled_and_reports_the_status);
    RUN_TEST(test_three_fragment_reply_is_acknowledged_fragment_by_fragment);
    RUN_TEST(test_multi_fragment_request_is_received_complete_by_the_lock);
    RUN_TEST(test_pairing_request_is_not_written_again_once_the_lock_answered_it);
    RUN_TEST(test_disconnect_closes_the_connection);
    RUN_TEST(test_disconnect_reported_by_the_ble_stack_is_only_acted_on_at_the_next_poll);
    RUN_TEST(test_scan_is_stopped_the_moment_the_lock_is_heard);
    RUN_TEST(test_fragment_the_lock_never_received_is_written_again_after_5_seconds);
    RUN_TEST(test_fragment_is_not_written_again_before_5_seconds_pass);
    RUN_TEST(test_fragment_is_written_again_until_the_lock_answers);
    RUN_TEST(test_advertisement_arriving_after_the_session_ended_is_ignored);
    RUN_TEST(test_refused_scan_is_not_logged_as_started_after_its_error);
    RUN_TEST(test_scan_that_misses_the_lock_is_logged_with_the_devices_seen);
    RUN_TEST(test_scan_that_hears_nothing_is_logged_as_a_silent_radio);
    RUN_TEST(test_scan_is_started_again_while_the_lock_is_not_found);
    RUN_TEST(test_command_completes_when_the_lock_shows_up_after_a_missed_scan);
    RUN_TEST(test_finding_the_lock_is_not_reported_as_a_missed_scan);
    RUN_TEST(test_failed_channel_discovery_drops_the_connection_without_talking_to_the_lock);
    RUN_TEST(test_closing_the_link_at_the_end_of_a_session_is_routine);
    RUN_TEST(test_a_link_end_is_routine_only_for_an_expected_close_by_this_side);
    RUN_TEST(test_lock_can_be_used_again_after_a_failed_channel_discovery);
    RUN_TEST(test_unsolicited_status_change_does_not_drop_the_unanswered_status_request);
    RUN_TEST(test_second_status_change_after_a_command_does_not_drop_the_status_request_it_follows);
    RUN_TEST(test_raw_lock_data_is_logged_at_trace_only);
    RUN_TEST(test_a_repeated_security_counter_is_a_warning_without_the_numbers);
    RUN_TEST(test_an_answer_with_a_wrong_authentication_value_is_logged_as_an_error);
    RUN_TEST(test_a_new_request_forgets_the_battery_and_the_signal_of_the_last_one);
    RUN_TEST(test_a_lock_that_is_heard_but_does_not_answer_has_a_signal_and_no_battery);
    RUN_TEST(test_a_movement_is_forgotten_when_its_session_ends_during_a_long_bluetooth_call);
    RUN_TEST(test_a_movement_is_not_written_behind_an_acknowledgement_that_outlasts_its_session);
    return UNITY_END();
}
