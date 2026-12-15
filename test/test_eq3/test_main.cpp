#include <functional>
#include <string>
#include <unity.h>
#include "FakeClock.h"
#include "FakeSmartLock.h"
#include "Log.h"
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
    Log::setSink([](const std::string &) {});
    nextRandom = 0;
}

void tearDown() {}

void test_status_request_reports_the_lock_status() {
    // Given a locked lock in range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.lockStatus = FakeSmartLock::STATUS_LOCKED;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; });

    // Then the lock reports it is locked
    TEST_ASSERT_EQUAL(LOCKED, keyble._LockStatus);
}

void test_status_request_records_the_signal_strength_of_the_lock() {
    // Given a lock in range with a weak signal
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.rssi = -91;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; });

    // Then the RSSI seen while scanning is kept
    TEST_ASSERT_EQUAL(-91, keyble._RSSI);
}

void test_status_request_keeps_the_battery_flags() {
    // Given a lock in range with a low battery
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.battery = FakeSmartLock::BATTERY_LOW;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; });

    // Then the raw status data carries the low-battery flag
    TEST_ASSERT_EQUAL_HEX8(FakeSmartLock::BATTERY_LOW, (uint8_t) keyble.raw_data[1]);
}

void test_unlock_command_unlocks_the_lock_and_reports_it() {
    // Given a locked lock in range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.lockStatus = FakeSmartLock::STATUS_LOCKED;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;

    // When it is told to unlock
    keyble.unlock();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; });

    // Then the lock accepted the command and the new state is reported
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_UNLOCKED, radio.lockStatus);
    TEST_ASSERT_EQUAL(UNLOCKED, keyble._LockStatus);
}

void test_open_command_opens_the_lock_and_reports_it() {
    // Given a locked lock in range
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;

    // When it is told to open
    keyble.open();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; });

    // Then the lock opened and the new state is reported
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_OPEN, radio.lockStatus);
    TEST_ASSERT_EQUAL(OPENED, keyble._LockStatus);
}

void test_reply_with_a_wrong_authentication_value_is_ignored() {
    // Given a lock whose replies fail authentication
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.corruptReplyAuth = true;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; }, 10000);

    // Then no status is taken from the reply
    TEST_ASSERT_EQUAL(-1, keyble._LockStatus);
}

void test_multi_fragment_reply_is_acknowledged_with_a_well_formed_fragment() {
    // Given a lock that answers a status request in two fragments and waits for the acknowledgement in between
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.statusReplyFragments = 2;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; }, 10000);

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
    keyble._LockStatus = -1;

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; }, 10000);

    // Then the status from the assembled reply is reported
    TEST_ASSERT_EQUAL(UNLOCKED, keyble._LockStatus);
}

void test_three_fragment_reply_is_acknowledged_fragment_by_fragment() {
    // Given a lock that answers a status request in three fragments and waits for each acknowledgement
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.statusReplyFragments = 3;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; }, 10000);

    // Then the first two fragments were acknowledged and the lock status is reported
    TEST_ASSERT_EQUAL(2, radio.fragmentAcks.size());
    TEST_ASSERT_EQUAL_HEX8(0x82, (uint8_t) radio.fragmentAcks[0][2]);
    TEST_ASSERT_EQUAL_HEX8(0x01, (uint8_t) radio.fragmentAcks[1][2]);
    TEST_ASSERT_EQUAL(LOCKED, keyble._LockStatus);
}

void test_disconnect_closes_the_connection() {
    // Given a connected lock that answered a status request
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; });

    // When the connection is closed
    keyble.disconnect();
    radio.deliverEvents();

    // Then the client is disconnected
    TEST_ASSERT_EQUAL(DISCONNECTED, keyble.state.connectionState);
}

void test_fragment_the_lock_never_received_is_written_again_after_5_seconds() {
    // Given a lock that loses the first write of the client
    FakeClock clock;
    FakeSmartLock radio(LOCK_ADDRESS, USER_KEY);
    radio.writesToLose = 1;
    eQ3 keyble(radio, clock, countingRandom, LOCK_ADDRESS, USER_KEY, USER_ID);
    keyble._LockStatus = -1;

    // When the status is requested and the lock stays silent
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; }, 20000);

    // Then the lost fragment is written again and the request succeeds
    TEST_ASSERT_EQUAL(LOCKED, keyble._LockStatus);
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
    keyble._LockStatus = -1;

    // When the status is requested
    keyble.updateInfo();
    runUntil(keyble, radio, clock, [&] { return keyble._LockStatus != -1; }, 30000);

    // Then the fragment is resent until the lock answers and the request succeeds
    TEST_ASSERT_EQUAL(LOCKED, keyble._LockStatus);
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

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_status_request_reports_the_lock_status);
    RUN_TEST(test_status_request_records_the_signal_strength_of_the_lock);
    RUN_TEST(test_status_request_keeps_the_battery_flags);
    RUN_TEST(test_unlock_command_unlocks_the_lock_and_reports_it);
    RUN_TEST(test_open_command_opens_the_lock_and_reports_it);
    RUN_TEST(test_reply_with_a_wrong_authentication_value_is_ignored);
    RUN_TEST(test_multi_fragment_reply_is_acknowledged_with_a_well_formed_fragment);
    RUN_TEST(test_multi_fragment_reply_is_assembled_and_reports_the_status);
    RUN_TEST(test_three_fragment_reply_is_acknowledged_fragment_by_fragment);
    RUN_TEST(test_disconnect_closes_the_connection);
    RUN_TEST(test_fragment_the_lock_never_received_is_written_again_after_5_seconds);
    RUN_TEST(test_fragment_is_not_written_again_before_5_seconds_pass);
    RUN_TEST(test_fragment_is_written_again_until_the_lock_answers);
    RUN_TEST(test_advertisement_arriving_after_the_session_ended_is_ignored);
    return UNITY_END();
}
