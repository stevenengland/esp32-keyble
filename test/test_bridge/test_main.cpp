#include <functional>
#include <regex>
#include <string>
#include <unity.h>
#include <vector>
#include "Bridge.h"
#include "BridgeOnFakeBoard.h"
#include "Compiler.h"
#include "Log.h"
#include "LogCapture.h"

namespace {
const std::string CARD_KEY = "ffeeddccbbaa99887766554433221100";
const uint32_t WATCHDOG_PERIOD_MS = 20000; // WDT_TIMEOUT in src/main.cpp
const uint32_t SECOND_MS = 1000;
const uint32_t MQTT_LAST_RESORT_MS = 30 * 60 * SECOND_MS;
const int FAILS_FOREVER = 1000000;

// How long the bridge takes to boot when nothing is looked up.
uint32_t bootMsWithoutLookup() {
    BridgeOnFakeBoard board;
    const uint32_t start = board.clock.millis();
    board.bridge.begin();
    return board.clock.millis() - start;
}

// Boots a bridge whose first connect to the broker fails this way and returns the line about it.
std::string brokerFailureLine(int state, const TlsError &tlsError) {
    LogCapture log;
    BridgeOnFakeBoard board;
    board.mqtt.connectFailures = 1;
    board.mqtt.failureState = state;
    board.mqtt.tlsError = tlsError;
    board.bridge.begin();
    TEST_ASSERT_EQUAL(1, log.count("event=connect_failed"));
    for (const LogCapture::Entry &entry : log.entries)
        if (entry.line.find("event=connect_failed") != std::string::npos)
            return entry.line;
    return "";
}
} // namespace

void setUp() {
    Log::setSink([](Log::Level, const std::string &) {});
    nextRandom = 0;
}

void tearDown() {
    Log::setSink(nullptr);
}

void test_boot_publishes_the_lock_state_battery_and_signal() {
    // Given a locked lock with a good battery in range
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;
    board.lock.rssi = -72;

    // When the bridge boots
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then the state, battery and signal strength are published
    TEST_ASSERT_EQUAL_STRING("locked", board.mqtt.lastPublished(TOPIC + "/state").c_str());
    TEST_ASSERT_EQUAL_STRING("true", board.mqtt.lastPublished(TOPIC + "/battery").c_str());
    TEST_ASSERT_EQUAL_STRING("-72", board.mqtt.lastPublished(TOPIC + "/rssi").c_str());
}

void test_boot_publishes_a_good_battery_when_other_status_flags_are_set() {
    // Given a lock that reports a good battery with another flag set, like the real lock
    BridgeOnFakeBoard board;
    board.lock.battery = FakeSmartLock::BATTERY_OK_WITH_FLAG;

    // When the bridge boots
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then the battery is published as good
    TEST_ASSERT_EQUAL_STRING("true", board.mqtt.lastPublished(TOPIC + "/battery").c_str());
}

void test_boot_publishes_a_low_battery_when_other_status_flags_are_set() {
    // Given a lock that reports a low battery with another flag set
    BridgeOnFakeBoard board;
    board.lock.battery = FakeSmartLock::BATTERY_LOW_WITH_FLAG;

    // When the bridge boots
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then the battery is published as low
    TEST_ASSERT_EQUAL_STRING("false", board.mqtt.lastPublished(TOPIC + "/battery").c_str());
}

void test_boot_publishes_an_rssi_of_minus_100_untruncated() {
    // Given a lock seen at the edge of the range
    BridgeOnFakeBoard board;
    board.lock.rssi = -100;

    // When the bridge boots
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then the full signal strength is published
    TEST_ASSERT_EQUAL_STRING("-100", board.mqtt.lastPublished(TOPIC + "/rssi").c_str());
}

void test_lock_command_locks_the_lock_and_publishes_locked() {
    // Given a booted bridge and an unlocked lock
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "unlocked"); });

    // When "3" (lock) arrives on the command topic
    board.bridge.onMqttMessage("3");
    board.runUntil([&] { return board.published("/state", "locked"); });

    // Then the lock is locked and that is published
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, board.lock.lockStatus);
    TEST_ASSERT_EQUAL_STRING("locked", board.mqtt.lastPublished(TOPIC + "/state").c_str());
}

void test_command_clears_the_command_topic_before_it_runs() {
    // Given a booted bridge that answered its boot status request
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.published.clear();

    // When "1" (status) arrives on the command topic
    board.bridge.onMqttMessage("1");
    board.bridge.loop();

    // Then the command topic is reset first, so other clients see that the command was taken
    TEST_ASSERT_EQUAL_STRING((TOPIC + "/command").c_str(), board.mqtt.published.at(0).first.c_str());
    TEST_ASSERT_EQUAL_STRING("0", board.mqtt.published.at(0).second.c_str());
}

void test_wifi_is_off_while_the_bridge_talks_to_the_lock() {
    // Given a booted bridge
    BridgeOnFakeBoard board;
    board.bridge.begin();

    // When the boot status request starts
    board.bridge.loop();

    // Then WiFi is off and the BLE radio is on
    TEST_ASSERT_FALSE(board.wifi.enabled);
    TEST_ASSERT_TRUE(board.radio.on);
}

void test_after_a_command_ble_is_off_and_wifi_is_back_on() {
    // Given a booted bridge
    BridgeOnFakeBoard board;
    board.bridge.begin();

    // When the boot status request completes
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then the BLE radio is off and WiFi is on again
    TEST_ASSERT_FALSE(board.radio.on);
    TEST_ASSERT_TRUE(board.wifi.enabled);
}

void test_lock_out_of_range_is_published_as_timeout() {
    // Given a lock that is out of range
    BridgeOnFakeBoard board;
    board.lock.inRange = false;

    // When the bridge boots and asks for the status
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "timeout"); });

    // Then "timeout" is published
    TEST_ASSERT_EQUAL_STRING("timeout", board.mqtt.lastPublished(TOPIC + "/state").c_str());
}

void test_command_that_timed_out_does_not_run_when_the_lock_is_back_in_range() {
    // Given a booted bridge whose "open" command timed out because the lock was out of range
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "locked"); });
    board.lock.inRange = false;
    board.bridge.onMqttMessage("4");
    board.runUntil([&] { return board.published("/state", "timeout"); });
    board.lock.inRange = true;
    board.mqtt.published.clear();

    // When "1" (status) arrives once the lock is back in range
    board.bridge.onMqttMessage("1");
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then the status is answered and the abandoned "open" never ran
    TEST_ASSERT_EQUAL_STRING("locked", board.mqtt.lastPublished(TOPIC + "/state").c_str());
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, board.lock.lockStatus);
}

void test_after_a_timeout_the_lock_connection_is_idle_and_no_longer_driven() {
    // Given a lock that advertises but refuses connections, so the command times out
    BridgeOnFakeBoard board;
    board.lock.acceptsConnections = false;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "timeout"); });
    int attemptsAtTimeout = board.lock.connectAttempts;

    // When the worker keeps running for a while with the BLE radio off
    board.runUntil([&] { return false; }, 5000);

    // Then the connection is idle and the BLE stack is left alone
    TEST_ASSERT_EQUAL(DISCONNECTED, board.keyble.state.connectionState);
    TEST_ASSERT_FALSE(board.radio.on);
    TEST_ASSERT_EQUAL(attemptsAtTimeout, board.lock.connectAttempts);
}

void test_command_after_a_timeout_starts_a_fresh_connection() {
    // Given a command that timed out because the lock refused the connection
    BridgeOnFakeBoard board;
    board.lock.acceptsConnections = false;
    board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "timeout"); });
    board.lock.acceptsConnections = true;
    int scansAtTimeout = board.lock.scans;

    // When the next command arrives
    board.bridge.onMqttMessage("3");
    board.runUntil([&] { return board.published("/state", "locked"); });

    // Then a new scan finds the lock and the command is executed
    TEST_ASSERT_GREATER_THAN(scansAtTimeout, board.lock.scans);
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, board.lock.lockStatus);
}

// Boots with the lock out of range, so the bridge ends up knowing nothing about the lock ("timeout").
static void bootWithUnknownLockState(BridgeOnFakeBoard &board) {
    board.lock.inRange = false;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "timeout"); });
    board.mqtt.published.clear();
    board.lock.inRange = true;
}

void test_toggle_with_unknown_state_unlocks_a_locked_lock() {
    // Given a bridge that lost track of the lock state, and the lock is back in range and locked
    BridgeOnFakeBoard board;
    bootWithUnknownLockState(board);
    board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;

    // When "5" (toggle) arrives
    board.bridge.onMqttMessage("5");
    board.runUntil([&] { return board.published("/state", "unlocked"); });

    // Then the lock is unlocked and that is published
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_UNLOCKED, board.lock.lockStatus);
    TEST_ASSERT_EQUAL_STRING("unlocked", board.mqtt.lastPublished(TOPIC + "/state").c_str());
}

void test_toggle_with_unknown_state_locks_an_unlocked_lock() {
    // Given a bridge that lost track of the lock state, and the lock is back in range and unlocked
    BridgeOnFakeBoard board;
    bootWithUnknownLockState(board);
    board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;

    // When "5" (toggle) arrives
    board.bridge.onMqttMessage("5");
    board.runUntil([&] { return board.published("/state", "locked"); });

    // Then the lock is locked and that is published
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, board.lock.lockStatus);
    TEST_ASSERT_EQUAL_STRING("locked", board.mqtt.lastPublished(TOPIC + "/state").c_str());
}

void test_toggle_with_unknown_state_locks_an_open_door() {
    // Given a bridge that lost track of the lock state, and the lock is back in range with its door open
    BridgeOnFakeBoard board;
    bootWithUnknownLockState(board);
    board.lock.lockStatus = FakeSmartLock::STATUS_OPEN;

    // When "5" (toggle) arrives
    board.bridge.onMqttMessage("5");
    board.runUntil([&] { return board.published("/state", "locked"); });

    // Then the lock is locked and that is published
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, board.lock.lockStatus);
    TEST_ASSERT_EQUAL_STRING("locked", board.mqtt.lastPublished(TOPIC + "/state").c_str());
}

void test_toggle_with_unknown_state_that_stays_unknown_publishes_the_outcome_after_one_timeout() {
    // Given a bridge that lost track of the lock state, and the lock stays out of range
    BridgeOnFakeBoard board;
    bootWithUnknownLockState(board);
    board.lock.inRange = false;
    uint32_t start = board.clock.millis();

    // When "5" (toggle) arrives
    board.bridge.onMqttMessage("5");
    board.runUntil([&] { return board.published("/state", "timeout"); });

    // Then "timeout" is published after a single answer timeout, not a second one for a command
    TEST_ASSERT_EQUAL_STRING("timeout", board.mqtt.lastPublished(TOPIC + "/state").c_str());
    TEST_ASSERT_TRUE(board.clock.millis() - start < LOCK_TIMEOUT * 2000 + 10000);
    TEST_ASSERT_TRUE(board.wifi.enabled);
}

void test_toggle_while_the_lock_is_moving_sends_no_command_and_publishes_moving_promptly() {
    // Given a bridge that lost track of the lock state, and the lock reports that it is moving
    BridgeOnFakeBoard board;
    bootWithUnknownLockState(board);
    board.lock.lockStatus = 1;
    uint32_t start = board.clock.millis();

    // When "5" (toggle) arrives
    board.bridge.onMqttMessage("5");
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then no lock or unlock was sent, "moving" is published and the bridge did not wait for the full timeout
    TEST_ASSERT_EQUAL(1, board.lock.lockStatus);
    TEST_ASSERT_EQUAL_STRING("moving", board.mqtt.lastPublished(TOPIC + "/state").c_str());
    TEST_ASSERT_TRUE(board.clock.millis() - start < 30000);
    TEST_ASSERT_FALSE(board.radio.on);
    TEST_ASSERT_TRUE(board.wifi.enabled);
}

void test_toggle_with_known_state_unlocks_a_locked_lock() {
    // Given a booted bridge that knows the lock is locked
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "locked"); });
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // When "5" (toggle) arrives
    board.bridge.onMqttMessage("5");
    board.runUntil([&] { return board.published("/state", "unlocked"); });

    // Then the lock is unlocked
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_UNLOCKED, board.lock.lockStatus);
    TEST_ASSERT_EQUAL_STRING("unlocked", board.mqtt.lastPublished(TOPIC + "/state").c_str());
}

void test_boot_restarts_the_board_when_wifi_never_connects() {
    // Given a WiFi network that never accepts the bridge
    BridgeOnFakeBoard board;
    board.wifi.checksUntilConnected = -1;

    // When the bridge boots
    bool restarted = false;
    try {
        board.bridge.begin();
    } catch (const BoardRestarted &) {
        restarted = true;
    }

    // Then the board restarts
    TEST_ASSERT_TRUE(restarted);
}

void test_wifi_loss_that_never_recovers_restarts_the_board_without_a_watchdog_reset() {
    // Given a running bridge, watched by the watchdog, that then loses WiFi for good
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.board.armWatchdog();
    board.wifi.setEnabled(false);
    board.wifi.checksUntilConnected = -1;

    // When the bridge tries to reconnect
    bool restarted = false;
    try {
        board.bridge.loop();
    } catch (const BoardRestarted &) {
        restarted = true;
    }

    // Then it gives up with a deliberate restart, and the watchdog was fed in time
    TEST_ASSERT_TRUE(restarted);
    TEST_ASSERT_LESS_THAN_UINT32(WATCHDOG_PERIOD_MS, board.board.longestUnfedMs());
}

void test_wifi_outage_longer_than_the_watchdog_period_is_survived() {
    // Given a running bridge, watched by the watchdog, whose WiFi is back after 30 s
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.board.armWatchdog();
    board.wifi.setEnabled(false);
    board.wifi.enabled = true;
    board.wifi.checksUntilConnected = 60; // one check per 500 ms

    // When the bridge reconnects
    board.bridge.loop();

    // Then WiFi is back and the watchdog never ran out
    TEST_ASSERT_TRUE(board.wifi.isConnected());
    TEST_ASSERT_LESS_THAN_UINT32(WATCHDOG_PERIOD_MS, board.board.longestUnfedMs());
}

void test_mqtt_reconnect_retries_are_paced_and_keep_the_watchdog_fed() {
    // Given a running bridge, watched by the watchdog, that lost the broker for 12 attempts
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.board.armWatchdog();
    board.mqtt.dropSession();
    board.mqtt.connectFailures = 12;
    int attemptsBefore = board.mqtt.connectAttempts;
    uint32_t start = board.clock.millis();

    // When the bridge reconnects
    board.bridge.loop();

    // Then it connects, waited between the retries and fed the watchdog meanwhile
    TEST_ASSERT_TRUE(board.mqtt.connected());
    TEST_ASSERT_EQUAL(13, board.mqtt.connectAttempts - attemptsBefore);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(12 * 1000, board.clock.millis() - start);
    TEST_ASSERT_LESS_THAN_UINT32(WATCHDOG_PERIOD_MS, board.board.longestUnfedMs());
}

// Gap in seconds between connect attempt n and n + 1.
uint32_t gapAfterAttemptSeconds(const FakeMqtt &mqtt, size_t n) {
    return (mqtt.attemptTimes.at(n + 1) - mqtt.attemptTimes.at(n)) / SECOND_MS;
}

void test_mqtt_retries_back_off_from_5_seconds_up_to_60_seconds() {
    // Given a running bridge that loses the broker for 8 attempts
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.dropSession();
    board.mqtt.attemptTimes.clear();
    board.mqtt.connectFailures = 8;

    // When the bridge reconnects
    board.bridge.loop();

    // Then the waits between attempts double from 5 s and stay at 60 s
    const uint32_t expectedSeconds[] = {5, 10, 20, 40, 60, 60, 60, 60};
    for (size_t i = 0; i < 8; i++)
        TEST_ASSERT_EQUAL_UINT32(expectedSeconds[i], gapAfterAttemptSeconds(board.mqtt, i));
}

void test_mqtt_backoff_starts_over_after_a_successful_connect() {
    // Given a running bridge that already needed a long backoff once
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.dropSession();
    board.mqtt.connectFailures = 4;
    board.bridge.loop();
    TEST_ASSERT_TRUE(board.mqtt.connected());

    // When the broker is lost again and the first retry fails
    board.mqtt.dropSession();
    board.mqtt.attemptTimes.clear();
    board.mqtt.connectFailures = 1;
    board.bridge.loop();

    // Then the retry comes after 5 s again
    TEST_ASSERT_EQUAL_UINT32(5, gapAfterAttemptSeconds(board.mqtt, 0));
}

void test_mqtt_failure_is_logged_in_plain_words() {
    // Given a broker that refuses the bridge's credentials
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.dropSession();
    board.mqtt.connectFailures = 1;
    board.mqtt.failureState = 4;
    LogCapture log;

    // When the bridge reconnects
    board.bridge.loop();

    // Then the log says what went wrong, not only the code
    TEST_ASSERT_TRUE(log.contains("level=warning area=MQTT event=connect_failed reason=bad_credentials rc=4"));
}

void test_mqtt_failure_to_reach_the_broker_is_logged_as_a_network_problem() {
    // Given a broker the bridge cannot reach (network or TLS)
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.dropSession();
    board.mqtt.connectFailures = 1;
    board.mqtt.failureState = -2;
    LogCapture log;

    // When the bridge reconnects
    board.bridge.loop();

    // Then the log points at the network or TLS connection
    TEST_ASSERT_TRUE(log.contains("level=warning area=MQTT event=connect_failed reason=network_or_tls_failure rc=-2"));
}

void test_wifi_loss_during_mqtt_retries_returns_to_the_wifi_reconnect() {
    // Given a running bridge whose broker is down and whose WiFi goes away during the retries
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.dropSession();
    board.mqtt.connectFailures = FAILS_FOREVER;
    board.mqtt.dropWifiAfterAttempts = board.mqtt.connectAttempts + 2;
    int attemptsBefore = board.mqtt.connectAttempts;
    LogCapture log;

    // When the bridge tries to reconnect
    board.bridge.loop();

    // Then it stops retrying the broker while WiFi is gone, and says so
    TEST_ASSERT_TRUE(log.contains("level=warning area=MQTT event=connect_aborted reason=wifi_lost"));
    TEST_ASSERT_EQUAL(2, board.mqtt.connectAttempts - attemptsBefore);
    TEST_ASSERT_FALSE(board.wifi.isConnected());

    // And when WiFi is back and the broker is up again, the next loops restore both
    board.wifi.checksUntilConnected = 0;
    board.mqtt.connectFailures = 0;
    board.runUntil([&] { return board.mqtt.connected(); });
    TEST_ASSERT_TRUE(board.wifi.isConnected());
    TEST_ASSERT_TRUE(board.mqtt.connected());
}

void test_wifi_loss_during_mqtt_retries_at_boot_returns_to_the_wifi_connect() {
    // Given a broker that is down at boot and WiFi that goes away during the retries
    BridgeOnFakeBoard board;
    board.mqtt.connectFailures = 2;
    board.mqtt.dropWifiAfterAttempts = 2;

    // When the bridge boots
    board.bridge.begin();

    // Then it rejoined WiFi and connected to the broker
    TEST_ASSERT_TRUE(board.wifi.isConnected());
    TEST_ASSERT_TRUE(board.mqtt.connected());
    TEST_ASSERT_EQUAL(3, board.mqtt.connectAttempts);
}

void test_broker_down_for_30_minutes_with_wifi_up_restarts_the_board() {
    // Given a running bridge, watched by the watchdog, whose broker never comes back
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.board.armWatchdog();
    board.mqtt.dropSession();
    board.mqtt.connectFailures = FAILS_FOREVER;
    board.mqtt.failureState = 4; // the broker answers every time, and refuses the password
    uint32_t start = board.clock.millis();
    LogCapture log;

    // When the bridge keeps trying
    bool restarted = false;
    try {
        board.bridge.loop();
    } catch (const BoardRestarted &) {
        restarted = true;
    }

    // Then it restarts deliberately after 30 minutes, saying so, with the watchdog fed throughout
    uint32_t waited = board.clock.millis() - start;
    TEST_ASSERT_TRUE(restarted);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(MQTT_LAST_RESORT_MS, waited);
    TEST_ASSERT_LESS_THAN_UINT32(MQTT_LAST_RESORT_MS + 2 * 60 * SECOND_MS, waited);
    // The reason holds for every cause: the connect_failed warnings before it name it.
    TEST_ASSERT_EQUAL_STRING("level=error area=Boot event=restart reason=mqtt_connect_failed",
                             log.entries.back().line.c_str());
    TEST_ASSERT_LESS_THAN_UINT32(WATCHDOG_PERIOD_MS, board.board.longestUnfedMs());
}

void test_broker_down_at_boot_for_30_minutes_restarts_the_board() {
    // Given a broker that never answers
    BridgeOnFakeBoard board;
    board.mqtt.connectFailures = FAILS_FOREVER;

    // When the bridge boots
    bool restarted = false;
    try {
        board.bridge.begin();
    } catch (const BoardRestarted &) {
        restarted = true;
    }

    // Then the board restarts
    TEST_ASSERT_TRUE(restarted);
}

void test_broker_outage_shorter_than_30_minutes_does_not_restart_the_board() {
    // Given a broker that is back after 29 minutes
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.dropSession();
    board.mqtt.connectFailures = 31; // 5+10+20+40 s, then 27 waits of 60 s: about 28 minutes

    // When the bridge reconnects
    board.bridge.loop();

    // Then it is connected again without a restart
    TEST_ASSERT_TRUE(board.mqtt.connected());
}

void test_start_after_a_watchdog_reset_is_logged_as_a_warning_with_the_reason() {
    // Given a board that last restarted because of the task watchdog
    BridgeOnFakeBoard board;
    board.board.lastReset = {"task_watchdog", true};
    LogCapture log;

    // When the bridge boots
    board.bridge.begin();

    // Then the first line says so
    TEST_ASSERT_EQUAL_STRING("level=warning area=Boot event=started reset_reason=task_watchdog",
                             log.entries.at(0).line.c_str());
}

void test_start_after_power_on_is_logged_at_info() {
    // Given a board that was powered on
    BridgeOnFakeBoard board;
    LogCapture log;

    // When the bridge boots
    board.bridge.begin();

    // Then the first line says so, and it is no warning
    TEST_ASSERT_EQUAL_STRING("level=info area=Boot event=started reset_reason=power_on",
                             log.entries.at(0).line.c_str());
}

void test_failed_wifi_join_logs_the_reason_before_the_restart() {
    // Given a WiFi network that never accepts the bridge
    BridgeOnFakeBoard board;
    board.wifi.checksUntilConnected = -1;
    LogCapture log;

    // When the bridge boots and gives up
    try {
        board.bridge.begin();
    } catch (const BoardRestarted &) {
    }

    // Then the last line before the restart is the reason
    TEST_ASSERT_EQUAL_STRING("level=error area=Boot event=restart reason=wifi_join_failed",
                             log.entries.back().line.c_str());
}

void test_wifi_join_check_is_logged_every_5_seconds() {
    // Given a WiFi network that never accepts the bridge
    BridgeOnFakeBoard board;
    board.wifi.checksUntilConnected = -1;
    std::vector<uint32_t> loggedAt;
    std::vector<std::string> lines;
    Log::setSink([&](Log::Level, const std::string &line) {
        if (line.find("event=join_pending") == std::string::npos)
            return;
        loggedAt.push_back(board.clock.millis());
        lines.push_back(line);
    });
    uint32_t start = board.clock.millis();

    // When the bridge tries to join until it restarts
    try {
        board.bridge.begin();
    } catch (const BoardRestarted &) {
    }

    // Then a debug line comes every 5 s, and the restart after 50.5 s as before
    TEST_ASSERT_EQUAL(11, lines.size());
    for (size_t i = 0; i < lines.size(); i++) {
        std::string expected = "level=debug area=WiFi event=join_pending waited_s=" + std::to_string(5 * i);
        TEST_ASSERT_EQUAL_STRING(expected.c_str(), lines[i].c_str());
        TEST_ASSERT_EQUAL_UINT32(start + 5000 * i, loggedAt[i]);
    }
    TEST_ASSERT_EQUAL_UINT32(start + 50500, board.clock.millis());
    Log::setSink([](Log::Level, const std::string &) {});
}

void test_commands_arriving_back_to_back_all_run_in_order_and_each_result_is_published() {
    // Given a booted bridge and a locked lock
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "locked"); });
    board.mqtt.published.clear();

    // When "2" (unlock) and "3" (lock) arrive before the bridge's next loop pass
    board.bridge.onMqttMessage("2");
    board.bridge.onMqttMessage("3");
    board.runUntil([&] { return board.publishedOn("/state").size() >= 2; });
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then both ran in arrival order: the lock ends locked and both results were published
    std::vector<std::string> expected = {"unlocked", "locked"};
    TEST_ASSERT_TRUE(expected == board.publishedOn("/state"));
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, board.lock.lockStatus);
}

void test_status_request_right_after_a_lock_command_does_not_swallow_the_lock_command() {
    // Given a booted bridge and an unlocked lock
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "unlocked"); });
    board.mqtt.published.clear();

    // When "3" (lock) and "1" (status) arrive back-to-back
    board.bridge.onMqttMessage("3");
    board.bridge.onMqttMessage("1");
    board.runUntil([&] { return board.publishedOn("/state").size() >= 2; });
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then the lock ends locked and both results were published
    std::vector<std::string> expected = {"locked", "locked"};
    TEST_ASSERT_TRUE(expected == board.publishedOn("/state"));
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, board.lock.lockStatus);
}

void test_command_arriving_while_the_lock_is_being_talked_to_runs_after_it() {
    // Given a booted bridge whose "unlock" command is on its way to the lock
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "locked"); });
    board.mqtt.published.clear();
    board.bridge.onMqttMessage("2");
    board.runUntil([&] { return board.radio.on; });

    // When "3" (lock) arrives on another path (the serial console) mid-session
    board.bridge.onMqttMessage("3");
    board.runUntil([&] { return board.publishedOn("/state").size() >= 2; });
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then it runs in a session of its own, after the unlock was published
    std::vector<std::string> expected = {"unlocked", "locked"};
    TEST_ASSERT_TRUE(expected == board.publishedOn("/state"));
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, board.lock.lockStatus);
}

void test_identical_commands_waiting_back_to_back_are_answered_once() {
    // Given a booted bridge
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "locked"); });
    board.mqtt.published.clear();

    // When "1" (status) arrives twice before the bridge reacts
    board.bridge.onMqttMessage("1");
    board.bridge.onMqttMessage("1");
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.runUntil([&] { return false; }, 30000);

    // Then the duplicate was coalesced: one answer
    TEST_ASSERT_EQUAL(1, board.publishedOn("/state").size());
}

void test_radio_is_powered_off_once_a_slow_link_has_closed() {
    // Given a lock whose link takes 4 s to close (supervision timeout at a weak signal),
    // and a watchdog that is watching
    BridgeOnFakeBoard board;
    board.radio.linkChecksUntilClosed = 40; // one check per 100 ms
    board.bridge.begin();
    board.board.armWatchdog();
    LogCapture log;

    // When the boot status request completes
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then the radio was powered off only after the link was down, the board was not restarted,
    // and the watchdog never ran out
    TEST_ASSERT_FALSE(board.radio.on);
    TEST_ASSERT_EQUAL(0, board.radio.powerOffsWhileLinkUp);
    TEST_ASSERT_LESS_THAN_UINT32(WATCHDOG_PERIOD_MS, board.board.longestUnfedMs());
    TEST_ASSERT_FALSE(log.contains("event=link_not_closed"));
}

void test_link_that_never_closes_is_powered_off_anyway_and_restarts_the_board_after_the_result_is_published() {
    // Given a lock whose link never closes
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;
    board.radio.linkChecksUntilClosed = -1;
    board.bridge.begin();
    LogCapture log;

    // When the boot status request completes
    bool restarted = false;
    try {
        board.runUntil([&] { return false; });
    } catch (const BoardRestarted &) {
        restarted = true;
    }

    // Then the result reached MQTT, the radio was powered off after the bounded wait
    // (WiFi must not share the air with a stuck BLE stack), and the board restarted
    TEST_ASSERT_TRUE(restarted);
    TEST_ASSERT_TRUE(log.contains("level=error area=BLE event=link_not_closed waited_ms=6000"));
    TEST_ASSERT_EQUAL_STRING("level=error area=Boot event=restart reason=ble_link_stuck",
                             log.entries.back().line.c_str());
    TEST_ASSERT_TRUE(board.published("/state", "locked"));
    TEST_ASSERT_FALSE(board.radio.on);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(board.radio.lastLinkCheckAt, board.radio.poweredOffAt);
}

void test_the_wait_for_the_link_to_close_is_bounded_and_keeps_the_watchdog_fed() {
    // Given a lock whose link never closes, and a watchdog that is watching
    BridgeOnFakeBoard board;
    board.radio.linkChecksUntilClosed = -1;
    board.bridge.begin();
    board.board.armWatchdog();

    // When the boot status request completes and the bridge gives up on the link
    try {
        board.runUntil([&] { return false; });
    } catch (const BoardRestarted &) {
    }

    // Then it waited about 6 s for the link, and the watchdog never ran out meanwhile
    uint32_t waitedMs = board.radio.lastLinkCheckAt - board.radio.firstLinkCheckAt;
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(6000, waitedMs);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(7000, waitedMs);
    TEST_ASSERT_LESS_THAN_UINT32(WATCHDOG_PERIOD_MS, board.board.longestUnfedMs());
}

void test_own_command_reset_coming_back_is_one_debug_line() {
    // Given a booted bridge
    BridgeOnFakeBoard board;
    board.bridge.begin();
    LogCapture log;

    // When the "0" it published to the command topic comes back
    board.bridge.onMqttMessage("0");

    // Then that is one complete debug line
    TEST_ASSERT_EQUAL(1, log.entries.size());
    TEST_ASSERT_EQUAL_STRING("level=debug area=Command event=command_reset_seen", log.entries[0].line.c_str());
}

void test_unknown_payload_is_a_warning_that_never_shows_the_payload() {
    // Given payloads of any size: a password or key can be sent to the command topic by mistake
    struct {
        const char *payload;
        const char *line;
    } cases[] = {
        {"0\n", "level=warning area=Command event=command_unknown length=2"},
        {"s3cr3t", "level=warning area=Command event=command_unknown length=6"},
        {"ffeeddccbbaa99887766554433221100", "level=warning area=Command event=command_unknown length=32"},
    };
    BridgeOnFakeBoard board;
    board.bridge.begin();
    for (const auto &expected : cases) {
        LogCapture log;

        // When the payload arrives
        board.bridge.onMqttMessage(expected.payload);

        // Then one line warns about it and tells its length only
        TEST_ASSERT_EQUAL(1, log.entries.size());
        TEST_ASSERT_EQUAL_STRING(expected.line, log.entries[0].line.c_str());
    }
}

void test_received_and_merged_commands_are_logged_by_name() {
    // Given a booted bridge whose boot status request is done
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    LogCapture log;

    // When "1" (status) arrives twice before the bridge reacts
    board.bridge.onMqttMessage("1");
    board.bridge.onMqttMessage("1");

    // Then both are logged, and that the second one was merged
    TEST_ASSERT_EQUAL(2, log.count("level=info area=Command event=command_received command=status"));
    TEST_ASSERT_EQUAL(1, log.count("level=info area=Command event=command_merged command=status"));
    TEST_ASSERT_EQUAL(3, log.entries.size());
}

void test_toggle_without_a_known_state_says_why_nothing_was_toggled() {
    // Given a bridge that lost track of the lock state, and the lock stays out of range
    BridgeOnFakeBoard board;
    bootWithUnknownLockState(board);
    board.lock.inRange = false;
    LogCapture log;

    // When "5" (toggle) arrives
    board.bridge.onMqttMessage("5");
    board.runUntil([&] { return log.contains("event=toggle_dropped"); });

    // Then the log says that it asked the lock and gave up
    TEST_ASSERT_TRUE(log.contains("level=info area=Command event=toggle_needs_status state=timeout"));
    TEST_ASSERT_TRUE(log.contains("level=warning area=Command event=toggle_dropped state=timeout"));
}

void test_reconnect_after_a_session_is_not_a_warning() {
    // Given a booted bridge
    BridgeOnFakeBoard board;
    board.bridge.begin();
    LogCapture log;

    // When a lock session has run and WiFi and MQTT are back
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then the reconnect is a debug matter
    TEST_ASSERT_TRUE(log.contains("level=debug area=WiFi event=rejoining"));
    TEST_ASSERT_TRUE(log.contains("level=debug area=MQTT event=reconnecting"));
    TEST_ASSERT_FALSE(log.contains("level=warning"));
    TEST_ASSERT_FALSE(log.contains("level=error"));
}

void test_connections_lost_while_idle_are_warnings() {
    // Given a bridge that is idle after its boot session
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    LogCapture log;

    // When the broker goes away, and later WiFi
    board.mqtt.dropSession();
    board.bridge.loop();
    TEST_ASSERT_EQUAL(1, log.count("level=warning area=MQTT event=connection_lost"));
    board.wifi.dropConnection();
    board.bridge.loop();

    // Then each loss is a warning
    TEST_ASSERT_EQUAL(1, log.count("level=warning area=WiFi event=connection_lost"));
}

void test_messages_the_broker_connection_refuses_are_logged_as_failures() {
    // Given a broker connection that refuses the subscription and every message
    BridgeOnFakeBoard board;
    board.mqtt.refusesSubscribe = true;
    board.mqtt.refusesPublish = true;
    LogCapture log;

    // When the bridge boots and wants to publish the lock state
    board.bridge.begin();
    board.runUntil([&] { return log.contains("topic=home/door/rssi"); });

    // Then the log names what did not get through, and claims nothing else
    TEST_ASSERT_TRUE(log.contains("level=error area=MQTT event=subscribe_failed topic=home/door/command"));
    TEST_ASSERT_TRUE(log.contains("level=warning area=MQTT event=publish_failed topic=home/door/state value=locked"));
    TEST_ASSERT_FALSE(log.contains("event=published"));
    TEST_ASSERT_FALSE(log.contains("event=subscribe_sent"));
    TEST_ASSERT_FALSE(log.contains("event=result_published"));
}

void test_accepted_messages_are_logged_with_topic_and_value() {
    // Given a booted bridge
    BridgeOnFakeBoard board;
    LogCapture log;

    // When it has read and published the lock state
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then subscription and messages are in the log
    TEST_ASSERT_TRUE(log.contains("level=debug area=MQTT event=subscribe_sent topic=home/door/command"));
    TEST_ASSERT_TRUE(log.contains("level=debug area=MQTT event=published topic=home/door/state value=locked"));
    TEST_ASSERT_FALSE(log.contains("event=publish_failed"));
}

void test_a_lock_that_gives_no_final_answer_is_a_failure_in_the_log() {
    struct {
        bool inRange;
        const char *line;
    } cases[] = {
        {false, "level=error area=Lock event=answer_timeout waited_s=71"},
        {true, "level=warning area=Lock event=moving_timeout waited_s=71"},
    };
    for (const auto &expected : cases) {
        // Given a lock that is out of range, or one that never stops moving
        BridgeOnFakeBoard board;
        board.lock.inRange = expected.inRange;
        board.lock.lockStatus = 1;
        LogCapture log;

        // When the bridge boots and asks for the status
        board.bridge.begin();
        board.runUntil([&] { return board.published("/task", "waiting"); });

        // Then the log says how long it waited, and for what
        TEST_ASSERT_TRUE_MESSAGE(log.contains(expected.line), expected.line);
    }
}

void test_pair_command_says_that_pairing_is_not_supported() {
    // Given a booted bridge without a card key
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    LogCapture log;

    // When "6" (pair) arrives
    board.bridge.onMqttMessage("6");
    board.bridge.loop();

    // Then the log says that it cannot work, and what is wrong with the card key
    TEST_ASSERT_TRUE(log.contains("level=warning area=Command event=pairing_not_supported"));
    TEST_ASSERT_TRUE(log.contains("level=warning area=Command event=card_key_invalid length=0 expected_length=56"));
}

// Checks that the lines hold these texts in this order; other lines may be in between.
void assertInOrder(const std::vector<std::string> &lines, const std::vector<std::string> &expected) {
    size_t next = 0;
    for (const std::string &line : lines)
        if (next < expected.size() && line.find(expected[next]) != std::string::npos)
            next++;
    TEST_ASSERT_TRUE_MESSAGE(next == expected.size(), next < expected.size() ? expected[next].c_str() : "");
}

void test_a_status_session_can_be_followed_at_info() {
    // Given a bridge that has booted with a locked lock in range
    BridgeOnFakeBoard board;
    LogCapture log;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.published.clear();

    // When a status command arrives and its result is published
    board.bridge.onMqttMessage("1");
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then info alone shows every stage
    std::vector<std::string> atInfo;
    for (const LogCapture::Entry &entry : log.entries)
        if (entry.level <= Log::Level::Info)
            atInfo.push_back(entry.line);
    assertInOrder(atInfo, {
        "area=Boot event=started reset_reason=power_on",
        "area=WiFi event=joined ssid=test-network ip=192.168.0.50 rssi=-60 quality_pct=80",
        "area=MQTT event=connected",
        "area=Command event=command_received command=status",
        "area=Command event=session_started command=status",
        "area=BLE event=lock_found address=00:1a:22:aa:bb:cc rssi=-70",
        "area=BLE event=lock_connected",
        "area=Lock event=state_received state=locked code=3",
        "area=Command event=session_finished state=locked duration_s=",
        "area=BLE event=link_closed reason=534",
        "area=MQTT event=result_published state=locked battery=good rssi=-70",
    });
    const std::regex format("level=(error|warning|info|debug|trace) "
                            "area=(Boot|WiFi|MQTT|BLE|Lock|Command|Log) event=[a-z][a-z0-9_]*"
                            "( [a-z][a-z0-9_]*=(\"([^\"\\\\]|\\\\.)*\"|[^\" =\\\\]+))*");
    for (const LogCapture::Entry &entry : log.entries)
        TEST_ASSERT_TRUE_MESSAGE(std::regex_match(entry.line, format), entry.line.c_str());
}

// Whether a log line shows the lock's user key or its card key, in either case.
bool showsAKey(std::string line) {
    for (char &c : line)
        c = (char) std::tolower((unsigned char) c);
    return line.find(USER_KEY) != std::string::npos || line.find(CARD_KEY) != std::string::npos;
}

void test_no_log_line_at_any_level_shows_a_key() {
    // Given a bridge that knows a user key and a complete key card
    BridgeOnFakeBoard board("M001A22AABBCCK" "FFEEDDCCBBAA99887766554433221100" "ABC1234567");
    LogCapture log;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // When it runs status, pair and an unanswered command, and gets keys as payloads by mistake
    for (const std::string &payload : {std::string("1"), std::string("6"), USER_KEY, CARD_KEY}) {
        board.mqtt.published.clear();
        board.bridge.onMqttMessage(payload);
        board.runUntil([&] { return board.published("/task", "waiting"); }, 100000);
    }
    board.lock.corruptReplyAuth = true;
    board.mqtt.published.clear();
    board.bridge.onMqttMessage("1");
    board.runUntil([&] { return board.published("/task", "waiting"); }, 100000);

    // Then all of that happened, and no line shows a key
    TEST_ASSERT_TRUE(log.contains("reason=wrong_auth_value"));
    TEST_ASSERT_EQUAL(2, log.count("event=command_unknown length=32"));
    for (const LogCapture::Entry &entry : log.entries)
        TEST_ASSERT_FALSE_MESSAGE(showsAKey(entry.line), "a line shows a key");
}

void test_the_key_check_notices_a_key() {
    // Given a line that does show a key
    LogCapture log;
    Log::trace("Lock", "leak", {{"key", string_to_hex(hexstring_to_string(USER_KEY))}});

    // When it is checked
    bool noticed = showsAKey(log.entries.at(0).line);

    // Then the check catches it
    TEST_ASSERT_TRUE(noticed);
}

void test_the_boot_lines_are_delivered_before_the_first_lock_session() {
    // Given a bridge with a log server
    BridgeOnFakeBoard board;
    board.logDelivery.onDeliver = [&] {
        TEST_ASSERT_TRUE(board.mqtt.connected());
        TEST_ASSERT_FALSE(board.radio.on);
    };

    // When it boots
    board.bridge.begin();

    // Then one delivery ran, after MQTT had connected, and the lock session starts after it
    TEST_ASSERT_EQUAL(1, board.logDelivery.attemptTimes.size());
    board.bridge.loop();
    TEST_ASSERT_TRUE(board.radio.on);
}

void test_an_idle_bridge_delivers_at_most_once_per_second() {
    // Given an idle bridge
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.logDelivery.attemptTimes.clear();

    // When it is idle for 10 seconds
    board.runUntil([] { return false; }, 10 * SECOND_MS);

    // Then it delivered about every second, never more often
    const std::vector<uint32_t> &times = board.logDelivery.attemptTimes;
    TEST_ASSERT_GREATER_OR_EQUAL(9, times.size());
    for (size_t i = 1; i < times.size(); i++)
        TEST_ASSERT_GREATER_OR_EQUAL_UINT32(SECOND_MS, times[i] - times[i - 1]);
}

void test_no_delivery_during_a_lock_session_or_before_its_result_is_published() {
    // Given an idle bridge with a log server
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.logDelivery.attemptTimes.clear();

    // When a status session runs
    board.logDelivery.onDeliver = [&] {
        TEST_ASSERT_FALSE(board.radio.on);
        TEST_ASSERT_TRUE(board.wifi.isConnected());
        TEST_ASSERT_TRUE(board.published("/task", "waiting")); // the last message of a result
    };
    board.bridge.onMqttMessage("1");
    board.bridge.loop();
    TEST_ASSERT_TRUE(board.radio.on);
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then no delivery ran meanwhile, and the next idle pass has one
    board.runUntil([&] { return !board.logDelivery.attemptTimes.empty(); }, 2 * SECOND_MS);
    TEST_ASSERT_EQUAL(1, board.logDelivery.attemptTimes.size());
}

void test_no_delivery_between_two_waiting_commands() {
    // Given an idle bridge that gets two commands at once
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.published.clear();
    std::vector<size_t> resultsAtDelivery;
    board.logDelivery.onDeliver = [&] { resultsAtDelivery.push_back(board.publishedOn("/state").size()); };

    // When both have run
    board.bridge.onMqttMessage("1");
    board.bridge.onMqttMessage("3");
    board.runUntil([&] { return !resultsAtDelivery.empty(); });

    // Then the first delivery came after the second result
    TEST_ASSERT_EQUAL(2, resultsAtDelivery.at(0));
}

void test_lines_are_delivered_while_the_broker_is_unreachable() {
    // Given a broker that refuses three times, and a log server that takes 2 seconds for each delivery
    BridgeOnFakeBoard board;
    board.mqtt.connectFailures = 3;
    board.logDelivery.attemptMs = 2000;
    int whileDisconnected = 0;
    board.logDelivery.onDeliver = [&] { whileDisconnected += board.mqtt.connected() ? 0 : 1; };

    // When the bridge boots
    board.bridge.begin();

    // Then it delivered in every wait, and the waits did not get longer
    TEST_ASSERT_GREATER_OR_EQUAL(3, whileDisconnected);
    TEST_ASSERT_EQUAL(5, gapAfterAttemptSeconds(board.mqtt, 0));
    TEST_ASSERT_EQUAL(10, gapAfterAttemptSeconds(board.mqtt, 1));
}

void test_no_delivery_while_a_command_waits_unread_in_the_connection() {
    // Given an owner who sends "lock" as soon as the result of a status session says "waiting"
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    board.bridge.begin();
    bool sent = false;
    board.alsoWhileWaiting = [&] {
        if (!sent && board.published("/task", "waiting")) {
            sent = true;
            board.mqtt.incoming.push_back("3");
        }
    };
    int deliveriesWithTheCommandUnread = 0;
    board.logDelivery.onDeliver = [&] { deliveriesWithTheCommandUnread += board.mqtt.incoming.empty() ? 0 : 1; };

    // When both sessions have run
    board.runUntil([&] { return board.publishedOn("/state").size() == 2; });

    // Then no delivery started while the command was waiting
    TEST_ASSERT_EQUAL(2, board.publishedOn("/state").size());
    TEST_ASSERT_EQUAL(0, deliveriesWithTheCommandUnread);
}

void test_the_boot_delivers_nothing_while_a_command_waits_unread() {
    // Given a server that needs no lookup, and a command that arrived while the bridge connected
    BridgeOnFakeBoard board;
    board.mqtt.incoming.push_back("3");

    // When the bridge boots
    board.bridge.begin();

    // Then there is no delivery
    TEST_ASSERT_EQUAL(0, board.logDelivery.attemptTimes.size());
}

void test_commands_that_arrive_during_the_boot_delivery_run_before_the_status_request() {
    // Given an unlocked lock, a slow log server, and an owner who sends "lock" and "unlock" meanwhile
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    board.logDelivery.attemptMs = 2000;
    board.logDelivery.onDeliver = [&] {
        if (board.logDelivery.attemptTimes.size() == 1)
            board.mqtt.incoming = {"3", "2"};
    };

    // When the bridge boots
    board.bridge.begin();

    // Then both were read before WiFi goes off
    TEST_ASSERT_TRUE(board.mqtt.incoming.empty());
    TEST_ASSERT_EQUAL(0, board.wifi.drops);

    // And each ran once, in order, and the status request of the boot came last
    LogCapture log;
    board.runUntil([&] { return board.publishedOn("/state").size() == 3; });
    board.runUntil([] { return false; }, 10 * SECOND_MS);
    const std::vector<std::string> expected = {"locked", "unlocked", "unlocked"};
    TEST_ASSERT_TRUE(expected == board.publishedOn("/state"));
    TEST_ASSERT_EQUAL(1, log.count("event=session_started command=lock"));
    TEST_ASSERT_EQUAL(1, log.count("event=session_started command=unlock"));
    TEST_ASSERT_EQUAL(1, log.count("event=session_started command=status"));
}

void test_a_status_request_during_the_boot_delivery_is_merged_with_the_one_of_the_boot() {
    // Given an owner who asks for the status while the boot lines are sent
    BridgeOnFakeBoard board;
    board.logDelivery.onDeliver = [&] {
        if (board.logDelivery.attemptTimes.size() == 1)
            board.mqtt.incoming.push_back("1");
    };

    // When the bridge has booted
    board.bridge.begin();
    TEST_ASSERT_TRUE(board.mqtt.incoming.empty());
    board.runUntil([] { return false; }, 60 * SECOND_MS);

    // Then one session answered both
    TEST_ASSERT_EQUAL(1, board.publishedOn("/state").size());
}

void test_all_commands_that_arrive_during_an_idle_delivery_run_in_order() {
    // Given an idle bridge with a slow log server, and an owner who sends two commands during a delivery
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.mqtt.published.clear();
    board.logDelivery.attemptMs = 2000;
    bool sent = false;
    board.logDelivery.onDeliver = [&] {
        if (!sent)
            board.mqtt.incoming = {"3", "2"};
        sent = true;
    };

    // When the bridge goes on
    board.runUntil([&] { return board.publishedOn("/state").size() == 2; });

    // Then both ran
    const std::vector<std::string> expected = {"locked", "unlocked"};
    TEST_ASSERT_TRUE(expected == board.publishedOn("/state"));
}

void test_no_delivery_while_the_broker_is_unreachable_and_a_command_waits() {
    // Given an idle bridge that gets a command, and then the broker is lost for three attempts
    BridgeOnFakeBoard board;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/task", "waiting"); });
    board.logDelivery.attemptTimes.clear();
    board.bridge.onMqttMessage("1");
    board.mqtt.dropSession();
    board.mqtt.connectFailures = 3;

    // When the bridge reconnects
    board.bridge.loop();

    // Then nothing was delivered: the command came first
    TEST_ASSERT_EQUAL(0, board.logDelivery.attemptTimes.size());
    TEST_ASSERT_TRUE(board.radio.on);
}

void test_the_watchdog_is_fed_right_before_and_after_a_delivery() {
    // Given a log server that takes the full 2 seconds
    BridgeOnFakeBoard board;
    board.logDelivery.attemptMs = 2000;
    board.logDelivery.onDeliver = [&] { TEST_ASSERT_EQUAL(0, board.board.unfedMs()); };

    // When the boot lines are delivered
    board.bridge.begin();

    // Then the watchdog was fed on both sides of it
    TEST_ASSERT_EQUAL(1, board.logDelivery.attemptTimes.size());
    TEST_ASSERT_EQUAL(0, board.board.unfedMs());
}

void test_the_server_can_be_looked_up_as_soon_as_wifi_has_joined() {
    // Given a bridge that has not booted yet
    BridgeOnFakeBoard board;
    int joins = 0;
    board.logDelivery.onNetworkJoined = [&] {
        joins++;
        TEST_ASSERT_TRUE(board.wifi.isConnected());
        TEST_ASSERT_FALSE(board.mqtt.connected());
    };

    // When it boots, and when it is back from its first lock session
    board.bridge.begin();
    TEST_ASSERT_EQUAL(1, joins);
    board.runUntil([&] { return board.published("/task", "waiting"); });

    // Then it told the log delivery each time, before MQTT was connected
    TEST_ASSERT_EQUAL(2, joins);
}

void test_the_boot_waits_for_the_address_and_then_delivers() {
    // Given a lookup that is answered one second after the point where the boot would go on
    const uint32_t bootMs = bootMsWithoutLookup();
    BridgeOnFakeBoard board;
    board.logDelivery.addressKnownAt = board.clock.millis() + bootMs + SECOND_MS;

    // When the bridge boots
    board.bridge.begin();

    // Then the lines are delivered once the address is known, with little delay and before the lock session
    TEST_ASSERT_EQUAL(1, board.logDelivery.attemptTimes.size());
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(board.logDelivery.addressKnownAt, board.logDelivery.attemptTimes[0]);
    TEST_ASSERT_LESS_THAN_UINT32(board.logDelivery.addressKnownAt + 200, board.logDelivery.attemptTimes[0]);
    TEST_ASSERT_FALSE(board.radio.on);
}

void test_the_boot_waits_at_most_2_seconds_for_the_address() {
    // Given a lookup that is never answered
    const uint32_t bootMs = bootMsWithoutLookup();
    BridgeOnFakeBoard board;
    board.logDelivery.addressKnownAt = UINT32_MAX;
    board.board.armWatchdog();
    const uint32_t start = board.clock.millis();

    // When the bridge boots
    board.bridge.begin();

    // Then it waited 2 seconds with the watchdog fed, delivered nothing, and starts the lock session
    TEST_ASSERT_EQUAL(bootMs + 2000, board.clock.millis() - start);
    TEST_ASSERT_LESS_THAN_UINT32(SECOND_MS, board.board.longestUnfedMs());
    TEST_ASSERT_EQUAL(0, board.logDelivery.attemptTimes.size());
    board.bridge.loop();
    TEST_ASSERT_TRUE(board.radio.on);
}

void test_the_boot_does_not_wait_when_a_command_is_already_there() {
    // Given a lookup that is never answered, and a lock command that arrived while the bridge connected
    const uint32_t bootMs = bootMsWithoutLookup();
    BridgeOnFakeBoard board;
    board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    board.logDelivery.addressKnownAt = UINT32_MAX;
    board.mqtt.incoming.push_back("3");
    const uint32_t start = board.clock.millis();

    // When the bridge boots
    board.bridge.begin();

    // Then there is no wait and no delivery
    TEST_ASSERT_EQUAL(bootMs, board.clock.millis() - start);
    TEST_ASSERT_EQUAL(0, board.logDelivery.attemptTimes.size());

    // And the command runs first
    board.runUntil([&] { return !board.publishedOn("/state").empty(); });
    TEST_ASSERT_EQUAL_STRING("locked", board.publishedOn("/state").at(0).c_str());
}

void test_a_command_that_arrives_during_the_wait_ends_it() {
    // Given a lookup that is never answered, and a command that arrives half a second into the wait
    const uint32_t bootMs = bootMsWithoutLookup();
    BridgeOnFakeBoard board;
    board.logDelivery.addressKnownAt = UINT32_MAX;
    const uint32_t start = board.clock.millis();
    board.alsoWhileWaiting = [&] {
        if (board.mqtt.incoming.empty() && board.clock.millis() - start >= bootMs + 500)
            board.mqtt.incoming.push_back("1");
    };

    // When the bridge boots
    board.bridge.begin();

    // Then the wait ended with it
    TEST_ASSERT_LESS_THAN_UINT32(bootMs + 700, board.clock.millis() - start);
    TEST_ASSERT_EQUAL(0, board.logDelivery.attemptTimes.size());
}

void test_a_failed_tls_handshake_is_logged_with_its_code_and_text() {
    TEST_ASSERT_EQUAL_STRING("level=warning area=MQTT event=connect_failed reason=network_or_tls_failure rc=-2 "
                             "tls_error=-29184 cause=\"SSL - An invalid SSL record was received\"",
                             brokerFailureLine(-2, {-29184, "SSL - An invalid SSL record was received"}).c_str());
}

void test_a_tls_code_without_a_text_is_logged_as_the_library_reports_it() {
    TEST_ASSERT_EQUAL_STRING("level=warning area=MQTT event=connect_failed reason=network_or_tls_failure rc=-2 "
                             "tls_error=-76 cause=\"UNKNOWN ERROR CODE (004C)\"",
                             brokerFailureLine(-2, {-76, "UNKNOWN ERROR CODE (004C)"}).c_str());
}

void test_a_value_that_is_no_tls_error_of_this_attempt_is_not_logged() {
    // Given
    struct {
        int state;
        int code;
    } cases[] = {
        {-2, -1},     // the connection was not opened at all
        {-2, 0},      // no TLS
        {-2, 54},     // left from the last successful connect
        {-4, -29184}, // the broker did not answer, the handshake had worked
    };
    for (const auto &other : cases) {
        // When the connect fails and the library holds this code
        const std::string line = brokerFailureLine(other.state, {other.code, "some text"});

        // Then the line ends with the state code
        const std::string end = " rc=" + std::to_string(other.state);
        TEST_ASSERT_EQUAL_STRING(end.c_str(), line.substr(line.size() - end.size()).c_str());
    }
}

// An idle bridge that is given a command; further ones arrive while it prepares the session, when WiFi
// is still on. Each wait of the bridge in that time is one step.
struct SessionStart {
    static const int STEPS = 4; // the reset, the radio, "working", the last wait before WiFi goes off

    BridgeOnFakeBoard board;
    LogCapture log;
    uint32_t wifiOffAfterMs = 0;

    explicit SessionStart(uint8_t lockStatus = FakeSmartLock::STATUS_UNLOCKED,
                          uint32_t statusCheckIntervalMin = STATUS_CHECK_INTERVAL_MIN,
                          void (*prepare)(FakeSmartLock &) = nullptr)
        : board("", {}, statusCheckIntervalMin) {
        if (prepare)
            prepare(board.lock);
        board.lock.lockStatus = lockStatus;
        board.radio.powerOnMs = 400;
        board.bridge.begin();
        board.runUntil([&] { return board.published("/task", "waiting"); });
        forgetThePast();
    }

    void forgetThePast() {
        board.mqtt.published.clear();
        log.entries.clear();
    }

    // Starts the session for a command that has arrived, and calls arrive() in the given step, counted from 1.
    void run(int step, std::function<void()> arrive) {
        int steps = 0;
        board.alsoWhileWaiting = [this, &steps, step, arrive] {
            if (board.wifi.enabled && ++steps == step)
                arrive();
        };
        const uint32_t start = board.clock.millis();
        board.bridge.loop();
        wifiOffAfterMs = board.clock.millis() - start;
        board.alsoWhileWaiting = nullptr;
        TEST_ASSERT_FALSE(board.wifi.enabled);
        TEST_ASSERT_EQUAL(STEPS, steps);
    }

    // Lets everything run that the bridge still has to do.
    void finish() {
        board.runUntil([] { return false; }, 120 * SECOND_MS);
    }

    // The commands of all sessions so far, oldest first, separated by spaces.
    std::string sessions() {
        const std::string marker = "event=session_started command=";
        std::string commands;
        for (const LogCapture::Entry &entry : log.entries) {
            const size_t at = entry.line.find(marker);
            if (at != std::string::npos)
                commands += (commands.empty() ? "" : " ") + entry.line.substr(at + marker.size());
        }
        return commands;
    }
};

void test_a_command_that_arrives_at_any_moment_before_wifi_goes_off_runs_once() {
    for (int step = 1; step <= SessionStart::STEPS; step++) {
        // Given an idle bridge that starts a status session
        SessionStart start;

        // When "lock" arrives in one of the steps before WiFi goes off
        start.board.mqtt.receive("1");
        start.run(step, [&] { start.board.mqtt.receive("3"); });
        start.finish();

        // Then it runs once, after the status request
        TEST_ASSERT_EQUAL_STRING("status lock", start.sessions().c_str());
        TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, start.board.lock.lockStatus);
    }
}

void test_all_commands_that_arrive_before_wifi_goes_off_are_read_and_run_in_order() {
    // Given an idle bridge that starts a status session
    SessionStart start;

    // When 15 commands arrive in the last step before WiFi goes off
    start.board.mqtt.receive("1");
    start.run(SessionStart::STEPS, [&] {
        for (int i = 0; i < 13; i++)
            start.board.mqtt.receive("1");
        start.board.mqtt.receive("3");
        start.board.mqtt.receive("2");
    });
    start.finish();

    // Then the repeated status requests were merged, and the last two commands run in the order they arrived
    TEST_ASSERT_EQUAL_STRING("status lock unlock", start.sessions().c_str());
}

void test_a_command_that_has_arrived_runs_although_the_connection_ends_before_wifi_goes_off() {
    for (bool wifiDrops : {false, true}) {
        // Given an idle bridge for which a status request and "lock" have arrived
        SessionStart start;
        start.board.mqtt.receive("1");
        start.board.mqtt.receive("3");

        // When the broker connection or WiFi is lost while the bridge prepares the status session
        start.run(2, [&] {
            if (wifiDrops)
                start.board.wifi.dropConnection();
            else
                start.board.mqtt.dropSession();
        });
        start.finish();

        // Then "lock" still runs
        TEST_ASSERT_EQUAL_STRING("status lock", start.sessions().c_str());
        TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, start.board.lock.lockStatus);
    }
}

void test_a_repeated_open_before_wifi_goes_off_opens_the_door_once() {
    for (int step = 0; step <= SessionStart::STEPS; step++) {
        // Given an idle bridge that prepares the session for "open"
        SessionStart start;

        // When the same command arrives again, right behind the first or in a step before WiFi goes off
        start.board.mqtt.receive("4");
        if (step == 0)
            start.board.mqtt.receive("4");
        start.run(step, [&] { start.board.mqtt.receive("4"); });
        start.finish();

        // Then the door is opened once, not a second time after the session
        TEST_ASSERT_EQUAL_STRING("open", start.sessions().c_str());
    }
}

void test_a_second_toggle_before_wifi_goes_off_cancels_the_first() {
    for (int step = 0; step <= SessionStart::STEPS; step++) {
        // Given an idle bridge with "toggle" waiting, on an unlocked lock
        SessionStart start;
        start.board.mqtt.receive("5");

        // When a second toggle arrives before WiFi goes off
        if (step == 0)
            start.board.mqtt.receive("5");
        start.run(step, [&] { start.board.mqtt.receive("5"); });
        start.finish();

        // Then the door does not move, and a status request answers instead
        TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
        TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_UNLOCKED, start.board.lock.lockStatus);
        TEST_ASSERT_EQUAL_STRING("unlocked", start.board.mqtt.lastPublished(TOPIC + "/state").c_str());
    }
}

void test_a_command_before_wifi_goes_off_runs_after_the_toggle_that_asked_for_the_status() {
    // Given a bridge that lost track of the state of a locked lock
    SessionStart start;
    bootWithUnknownLockState(start.board); // boots once more, with the lock out of range
    start.board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;
    start.forgetThePast();

    // When "toggle" arrives, and "lock" while the status session for it is prepared
    start.board.mqtt.receive("5");
    start.run(SessionStart::STEPS, [&] { start.board.mqtt.receive("3"); });
    start.finish();

    // Then the toggle directly follows its status request, and "lock" comes last
    TEST_ASSERT_EQUAL_STRING("status toggle lock", start.sessions().c_str());
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, start.board.lock.lockStatus);
}

void test_the_own_command_reset_is_read_before_wifi_goes_off_and_starts_nothing() {
    // Given an idle bridge
    SessionStart start;

    // When a status session runs and nothing else arrives
    start.board.mqtt.receive("1");
    start.run(0, nullptr);

    // Then the "0" it sent came back and was read, and WiFi went off after the LED, radio and last waits only
    TEST_ASSERT_EQUAL(1, start.log.count("event=command_reset_seen"));
    TEST_ASSERT_EQUAL_UINT32(300 + 400 + 300 + 200, start.wifiOffAfterMs);

    // And it starts no session
    start.finish();
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
}

void test_the_progress_adds_no_wait_before_wifi_goes_off() {
    // Given an idle bridge
    SessionStart start;

    // When the session for "lock" starts
    start.board.mqtt.receive("3");
    start.run(0, nullptr);

    // Then the progress is out, and WiFi went off after the LED, radio and last waits only
    TEST_ASSERT_TRUE(start.board.published("/lock_state", "locking"));
    TEST_ASSERT_EQUAL_UINT32(300 + 400 + 300 + 200, start.wifiOffAfterMs);
}

void test_a_session_that_moves_nothing_shows_no_progress() {
    const struct {
        const char *command;
        const char *lastMoment; // what arrives right before WiFi goes off
    } cases[] = {
        {"1", nullptr}, // status
        {"6", nullptr}, // pair
        {"5", "5"},     // two toggles cancel each other out
    };
    for (const auto &expected : cases) {
        // Given an idle bridge
        SessionStart start;

        // When the session for the command starts
        start.board.mqtt.receive(expected.command);
        start.run(SessionStart::STEPS, [&] {
            if (expected.lastMoment)
                start.board.mqtt.receive(expected.lastMoment);
        });

        // Then the lock state is left alone until the result is there
        TEST_ASSERT_EQUAL_MESSAGE(0, start.board.publishedOn("/lock_state").size(), expected.command);
    }
}

void test_a_toggle_shows_progress_only_in_the_session_that_moves_the_lock() {
    // Given a bridge that lost track of the state of a locked lock
    SessionStart start;
    bootWithUnknownLockState(start.board);
    start.board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;
    start.forgetThePast();

    // When "toggle" arrives, which needs a status session first
    start.board.mqtt.receive("5");
    start.finish();

    // Then the progress comes behind the state that the status session brought
    const std::vector<std::string> expected = {"locked", "unlocking", "unlocked"};
    TEST_ASSERT_TRUE(expected == start.board.publishedOn("/lock_state"));
}

void test_the_watchdog_is_fed_right_before_the_first_read() {
    // Given an idle bridge with two commands, and a read of the first one that took 15 seconds
    SessionStart start;
    std::vector<uint32_t> unfedMs;
    start.board.mqtt.onMessage = [&](const std::string &payload, bool kept) {
        unfedMs.push_back(start.board.board.unfedMs());
        start.board.clock.advance(unfedMs.size() == 1 ? 15 * SECOND_MS : 0);
        start.board.bridge.onMqttMessage(payload, kept);
    };
    start.board.mqtt.receive("1");
    start.board.mqtt.receive("3");

    // When the second one is read before the session is prepared
    start.run(0, nullptr);

    // Then the watchdog has its full period for it
    TEST_ASSERT_EQUAL_UINT32(0, unfedMs.at(1));
}

void test_the_watchdog_is_fed_right_before_the_last_read() {
    // Given an idle bridge. A packet that stalls can hold up a read for 15 seconds.
    SessionStart start;
    uint32_t unfedMs = UINT32_MAX;

    // When a command is read right before WiFi goes off
    start.board.mqtt.receive("1");
    start.run(SessionStart::STEPS, [&] {
        start.board.mqtt.receive("3");
        start.board.mqtt.onMessage = [&](const std::string &, bool) { unfedMs = start.board.board.unfedMs(); };
    });

    // Then the watchdog has its full period for it
    TEST_ASSERT_EQUAL_UINT32(0, unfedMs);
}

void test_a_command_sent_while_wifi_is_off_does_not_run_later() {
    // Given a bridge in a status session
    SessionStart start;
    start.board.mqtt.receive("1");
    start.run(0, nullptr);

    // When "open" is sent without the retain flag
    start.board.mqtt.receive("4");
    start.finish();

    // Then it never runs
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
}

void test_a_retained_command_runs_once_when_it_arrives_before_wifi_goes_off() {
    for (int step = 0; step <= SessionStart::STEPS; step++) {
        // Given an idle bridge that starts a status session
        SessionStart start;
        start.board.mqtt.receive("1");

        // When "open" is sent with the retain flag before WiFi goes off
        const auto sendRetained = [&] { start.board.mqtt.receive("4", true); };
        if (step == 0)
            sendRetained();
        start.run(step, sendRetained);
        start.finish();

        // Then it runs once, and the copy that the broker kept is cleared
        TEST_ASSERT_EQUAL_STRING("status open", start.sessions().c_str());
        TEST_ASSERT_EQUAL_STRING("", start.board.mqtt.retained.c_str());
        TEST_ASSERT_EQUAL(1, start.log.count("level=warning area=Command event=kept_command_ignored command=open"));
    }
}

void test_the_kept_copy_of_a_command_that_ran_does_not_move_the_door_again() {
    const struct {
        std::vector<std::string> sent; // the first one with the retain flag
        const char *sessions;
    } cases[] = {{{"4", "3"}, "status open lock"}, {{"5"}, "status toggle"}};
    for (const auto &expected : cases) {
        // Given a retained command that is not merged with its kept copy: a toggle, or one with another behind it
        SessionStart start;
        start.board.mqtt.receive("1");

        // When it arrives before WiFi goes off
        start.run(1, [&] {
            for (size_t i = 0; i < expected.sent.size(); i++)
                start.board.mqtt.receive(expected.sent[i], i == 0);
        });
        start.finish();

        // Then each command runs once, and the door stays as the last one left it
        TEST_ASSERT_EQUAL_STRING(expected.sessions, start.sessions().c_str());
        TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, start.board.lock.lockStatus);
    }
}

void test_a_command_that_the_broker_kept_while_the_bridge_was_away_is_ignored_and_cleared() {
    // Given a bridge in a status session, with WiFi off
    SessionStart start;
    start.board.mqtt.receive("1");
    start.run(0, nullptr);

    // When "open" is sent with the retain flag
    start.board.mqtt.receive("4", true);
    start.finish();

    // Then it does not run later, and the broker no longer has it
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
    TEST_ASSERT_EQUAL_STRING("", start.board.mqtt.retained.c_str());

    // And the empty message that cleared it is not taken for a command
    TEST_ASSERT_EQUAL(1, start.log.count("level=debug area=Command event=command_topic_cleared"));
    TEST_ASSERT_EQUAL(0, start.log.count("event=command_unknown"));
}

void test_a_command_that_the_broker_kept_does_not_run_at_boot() {
    // "status" and "pair" do not move the lock, but would also run again after every session
    for (const char *kept : {"4", "1", "6"}) {
        // Given a broker that keeps a command
        BridgeOnFakeBoard board;
        LogCapture log;
        board.mqtt.retained = kept;

        // When the bridge boots
        board.bridge.begin();
        board.runUntil([] { return false; }, 60 * SECOND_MS);

        // Then only the status request of the boot runs, and the broker no longer has the command
        TEST_ASSERT_EQUAL_MESSAGE(1, log.count("event=session_started"), kept);
        TEST_ASSERT_EQUAL_MESSAGE(1, log.count("event=session_started command=status"), kept);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("", board.mqtt.retained.c_str(), kept);
    }
}

void test_a_kept_command_that_cannot_be_cleared_still_never_runs() {
    for (bool refused : {true, false}) {
        // Given a broker that keeps an "open", and a clear that is refused or lost on the way
        SessionStart start;
        start.board.mqtt.retained = "4";
        start.board.mqtt.refusesClear = refused;
        start.board.mqtt.losesClear = !refused;

        // When the bridge subscribes after each of two sessions
        for (int session = 0; session < 2; session++) {
            start.board.mqtt.receive("1");
            start.finish();
        }

        // Then it was ignored both times
        TEST_ASSERT_EQUAL_STRING("status status", start.sessions().c_str());
        TEST_ASSERT_EQUAL(2, start.log.count("event=kept_command_ignored"));
        TEST_ASSERT_EQUAL(refused ? 2 : 0, start.log.count("level=warning area=MQTT event=clear_failed"));

        // And it is cleared as soon as that works
        start.board.mqtt.refusesClear = start.board.mqtt.losesClear = false;
        start.board.mqtt.receive("1");
        start.finish();
        TEST_ASSERT_EQUAL_STRING("", start.board.mqtt.retained.c_str());
        TEST_ASSERT_EQUAL_STRING("status status status", start.sessions().c_str());
    }
}

void test_a_fresh_command_that_crosses_with_the_clear_runs_once() {
    for (bool retain : {false, true}) {
        // Given a bridge that comes back from a session to a broker that keeps an "open"
        SessionStart start;
        start.board.mqtt.receive("1");
        start.run(0, nullptr);
        start.board.mqtt.receive("4", true);

        // When "lock" reaches the broker after the subscription and before the clear
        const auto handOver = start.board.mqtt.onMessage;
        start.board.mqtt.onMessage = [&](const std::string &payload, bool kept) {
            if (kept)
                start.board.mqtt.receive("3", retain);
            handOver(payload, kept);
        };
        start.finish();

        // Then "lock" runs once and "open" does not
        TEST_ASSERT_EQUAL_STRING("status lock", start.sessions().c_str());
        TEST_ASSERT_EQUAL_STRING("", start.board.mqtt.retained.c_str());
    }
}

void test_a_kept_command_reset_is_left_alone() {
    // Given a broker that keeps a "0", which is no command
    BridgeOnFakeBoard board;
    board.mqtt.retained = "0";

    // When the bridge boots
    board.bridge.begin();

    // Then other clients still find it there
    TEST_ASSERT_EQUAL_STRING("0", board.mqtt.retained.c_str());
}

// Gives an idle bridge this command, which then waits this long before its session can start.
std::string sessionsAfterWaiting(SessionStart &start, const std::string &command, uint32_t ms) {
    start.board.bridge.onMqttMessage(command);
    start.board.clock.advance(ms);
    start.finish();
    return start.sessions();
}

void test_a_command_that_moves_the_lock_expires_after_60_seconds() {
    const std::pair<const char *, const char *> commands[] = {
        {"2", "unlock"}, {"3", "lock"}, {"4", "open"}, {"5", "toggle"}};
    for (const auto &command : commands) {
        // Given a command that waited 60 seconds, then it still runs
        SessionStart inTime;
        TEST_ASSERT_EQUAL_STRING(command.second, sessionsAfterWaiting(inTime, command.first, 60000).c_str());

        // Given one that waited longer, then it is dropped, with one warning
        SessionStart late;
        TEST_ASSERT_EQUAL_STRING("", sessionsAfterWaiting(late, command.first, 61000).c_str());
        TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_UNLOCKED, late.board.lock.lockStatus);
        TEST_ASSERT_EQUAL(1, late.log.count(std::string("level=warning area=Command event=command_dropped command=") +
                                            command.second + " reason=too_old age_s=61"));
        TEST_ASSERT_EQUAL(1, late.log.count("level=warning"));
    }
}

void test_an_expired_command_shows_no_progress() {
    // Given an idle bridge
    SessionStart start;

    // When it gets to a "lock" that is too old
    const std::string sessions = sessionsAfterWaiting(start, "3", 61 * SECOND_MS);

    // Then nothing runs, and the lock state is left alone
    TEST_ASSERT_EQUAL_STRING("", sessions.c_str());
    TEST_ASSERT_EQUAL(0, start.board.publishedOn("/lock_state").size());
}

void test_a_status_request_does_not_expire() {
    SessionStart start;
    TEST_ASSERT_EQUAL_STRING("status", sessionsAfterWaiting(start, "1", 10 * 60 * SECOND_MS).c_str());
}

void test_a_merged_command_counts_from_its_last_repetition() {
    // Given an "open" that has waited 40 seconds
    SessionStart start;
    start.board.bridge.onMqttMessage("4");
    start.board.clock.advance(40 * SECOND_MS);

    // When it is repeated and waits another 40 seconds
    // Then it runs, once
    TEST_ASSERT_EQUAL_STRING("open", sessionsAfterWaiting(start, "4", 40 * SECOND_MS).c_str());
}

void test_the_age_is_right_when_the_clock_wraps() {
    for (uint32_t waitedMs : {40 * SECOND_MS, 80 * SECOND_MS}) {
        // Given a bridge that has run for 49.7 days, 10 seconds before its clock starts again at 0
        SessionStart start;
        start.board.clock.advance(UINT32_MAX - 10 * SECOND_MS - start.board.clock.millis());
        start.board.startedAt = start.board.clock.millis();

        // When "open" waits across that moment, then only its real age counts
        TEST_ASSERT_EQUAL_STRING(waitedMs > 60000 ? "" : "open", sessionsAfterWaiting(start, "4", waitedMs).c_str());
    }
}

void test_an_open_behind_a_session_without_an_answer_is_dropped() {
    // Given a lock that is out of range, and a status session for which "open" arrives just in time
    SessionStart start;
    start.board.lock.inRange = false;
    start.board.mqtt.receive("1");
    start.run(SessionStart::STEPS, [&] { start.board.mqtt.receive("4"); });

    // When the session gives up after 71 seconds and the lock is back
    start.board.runUntil([&] { return start.board.published("/state", "timeout"); });
    start.board.lock.inRange = true;
    start.finish();

    // Then the door does not open any more
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
    TEST_ASSERT_EQUAL(1, start.log.count("event=command_dropped command=open reason=too_old"));
}

void test_an_open_that_waited_for_the_broker_is_dropped() {
    // Given an "open" that arrives just before WiFi goes off, and a broker that is then away for 75 seconds
    SessionStart start;
    start.board.mqtt.receive("1");
    start.run(SessionStart::STEPS, [&] { start.board.mqtt.receive("4"); });
    start.board.mqtt.connectFailures = 4;

    // When the bridge is connected again
    start.finish();

    // Then the door does not open any more
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
    TEST_ASSERT_EQUAL(1, start.log.count("event=command_dropped command=open reason=too_old"));
}

void test_a_toggle_whose_status_session_took_too_long_moves_nothing() {
    // Given a bridge that lost track of the state, and a broker that goes away during the status session for a toggle
    SessionStart start;
    bootWithUnknownLockState(start.board);
    start.forgetThePast();
    start.board.mqtt.receive("5");
    start.run(0, nullptr);
    start.board.mqtt.connectFailures = 4;

    // When the bridge is connected again
    start.finish();

    // Then the toggle is dropped
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
    TEST_ASSERT_EQUAL(1, start.log.count("event=command_dropped command=toggle reason=too_old"));

    // And the next toggle works as usual
    start.forgetThePast();
    start.board.mqtt.receive("5");
    start.finish();
    TEST_ASSERT_EQUAL_STRING("toggle", start.sessions().c_str());
}

void test_two_toggles_of_different_age_move_nothing() {
    // Given a toggle that is too old
    SessionStart start;
    start.board.bridge.onMqttMessage("5");
    start.board.clock.advance(61 * SECOND_MS);

    // When a second one arrives, also with a status request in between
    start.board.bridge.onMqttMessage("1");
    start.board.bridge.onMqttMessage("5");
    start.finish();

    // Then there is no door movement
    TEST_ASSERT_EQUAL_STRING("status status", start.sessions().c_str());
}

void test_two_toggles_with_an_unknown_state_move_nothing() {
    for (bool duringStatusSession : {true, false}) {
        // Given a bridge that lost track of the state of a locked lock, and a toggle that asks for it
        SessionStart start;
        bootWithUnknownLockState(start.board);
        start.board.lock.lockStatus = FakeSmartLock::STATUS_LOCKED;
        start.forgetThePast();
        start.board.mqtt.receive("5");

        // When a second toggle arrives before WiFi goes off, or after that status session
        start.run(SessionStart::STEPS, [&] {
            if (duringStatusSession)
                start.board.mqtt.receive("5");
        });
        if (!duringStatusSession) {
            bool sent = false;
            start.board.alsoWhileWaiting = [&] {
                if (!sent && start.board.published("/state", "locked")) {
                    sent = true;
                    start.board.mqtt.receive("5");
                }
            };
            start.board.runUntil([&] { return sent; });
            start.board.alsoWhileWaiting = nullptr;
        }
        start.finish();

        // Then there is no door movement, and a later toggle still works
        TEST_ASSERT_EQUAL_STRING(duringStatusSession ? "status" : "status status", start.sessions().c_str());
        start.forgetThePast();
        start.board.mqtt.receive("5");
        start.finish();
        TEST_ASSERT_EQUAL_STRING("toggle", start.sessions().c_str());
    }
}

void test_three_toggles_are_one() {
    SessionStart start;
    for (int i = 0; i < 3; i++)
        start.board.mqtt.receive("5");
    start.finish();
    TEST_ASSERT_EQUAL_STRING("status toggle", start.sessions().c_str());
}

void test_a_toggle_behind_an_expired_command_is_dropped_with_it() {
    // Given a "lock" that is too old, and a newer toggle that was meant to follow it
    SessionStart start;
    start.board.bridge.onMqttMessage("3");
    start.board.clock.advance(55 * SECOND_MS);
    start.board.bridge.onMqttMessage("1");

    // When the bridge gets to them
    const std::string sessions = sessionsAfterWaiting(start, "5", 6 * SECOND_MS);

    // Then only the status request runs
    TEST_ASSERT_EQUAL_STRING("status", sessions.c_str());
    TEST_ASSERT_EQUAL(1, start.log.count("event=command_dropped command=lock reason=too_old age_s=61"));
    TEST_ASSERT_EQUAL(1, start.log.count("event=command_dropped command=toggle reason=followed_a_dropped_command age_s=6"));
}

void test_a_toggle_that_follows_a_fresh_command_survives_an_expired_one() {
    // Given a "lock" that is too old, and a newer "unlock" and toggle
    SessionStart start(FakeSmartLock::STATUS_LOCKED);
    start.board.bridge.onMqttMessage("3");
    start.board.clock.advance(61 * SECOND_MS);
    start.board.bridge.onMqttMessage("2");
    start.board.bridge.onMqttMessage("5");

    // When the bridge gets to them, then the newer two run
    start.finish();
    TEST_ASSERT_EQUAL_STRING("unlock toggle", start.sessions().c_str());
    TEST_ASSERT_EQUAL(FakeSmartLock::STATUS_LOCKED, start.board.lock.lockStatus);
}

// What the broker keeps for one of the bridge's topics.
std::string kept(BridgeOnFakeBoard &board, const std::string &suffix) {
    return board.mqtt.kept(TOPIC + suffix);
}

void test_the_broker_keeps_online_until_the_connection_breaks_and_offline_after_that() {
    // Given an idle bridge
    SessionStart start;
    TEST_ASSERT_EQUAL_STRING("online", kept(start.board, "/availability").c_str());

    // When the connection breaks
    start.board.mqtt.dropSession();

    // Then whoever asks the broker finds "offline", until the bridge is back
    TEST_ASSERT_EQUAL_STRING("offline", kept(start.board, "/availability").c_str());
    start.board.bridge.loop();
    TEST_ASSERT_EQUAL_STRING("online", kept(start.board, "/availability").c_str());
}

void test_the_bridge_is_online_only_once_it_has_subscribed() {
    // Given a bridge that boots
    BridgeOnFakeBoard board;
    LogCapture log;

    // When it has connected for the first time
    board.bridge.begin();

    // Then it subscribed before it said "online"
    std::vector<std::string> lines;
    for (const LogCapture::Entry &entry : log.entries)
        lines.push_back(entry.line);
    assertInOrder(lines, {
        "event=connected",
        "event=subscribe_sent topic=home/door/command",
        "event=published topic=home/door/availability value=online",
    });
}

void test_a_connection_that_breaks_before_a_session_is_a_failure_until_the_bridge_is_back() {
    for (bool wifiDrops : {false, true}) {
        // Given an idle bridge that prepares a status session
        SessionStart start;
        start.board.mqtt.receive("1");

        // When the broker connection or WiFi breaks before the bridge says goodbye
        start.run(2, [&] {
            if (wifiDrops)
                start.board.wifi.dropConnection();
            else
                start.board.mqtt.dropSession();
        });

        // Then the broker says "offline", and "online" again after the session
        TEST_ASSERT_EQUAL_STRING("offline", kept(start.board, "/availability").c_str());
        start.finish();
        TEST_ASSERT_EQUAL_STRING("online", kept(start.board, "/availability").c_str());
    }
}

void test_a_bridge_whose_subscription_is_refused_is_not_online() {
    // Given a connection that refuses the subscription, so that no command can arrive
    BridgeOnFakeBoard board;
    board.mqtt.refusesSubscribe = true;

    // When the bridge boots
    board.bridge.begin();

    // Then it does not claim to be there
    TEST_ASSERT_EQUAL_STRING("", kept(board, "/availability").c_str());
}

void test_a_lock_session_does_not_look_like_a_failure() {
    // Given an idle bridge
    SessionStart start;

    // When a status session runs
    start.board.mqtt.receive("1");
    start.run(0, nullptr);

    // Then the broker still says "online" while WiFi is off, and published no last will up to the end
    TEST_ASSERT_EQUAL_STRING("online", kept(start.board, "/availability").c_str());
    start.finish();
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
    TEST_ASSERT_EQUAL(0, start.board.mqtt.lastWillsPublished);
}

void test_the_broker_keeps_the_values_but_no_command() {
    // Given an idle bridge with a lock that is unlocked, heard at -70 dBm and has a good battery
    SessionStart start;

    // When a status session starts
    start.board.mqtt.receive("1");
    start.run(0, nullptr);

    // Then the broker keeps "working", and after the session the result
    TEST_ASSERT_EQUAL_STRING("working", kept(start.board, "/task").c_str());
    start.finish();
    TEST_ASSERT_EQUAL_STRING("unlocked", kept(start.board, "/state").c_str());
    TEST_ASSERT_EQUAL_STRING("waiting", kept(start.board, "/task").c_str());
    TEST_ASSERT_EQUAL_STRING("true", kept(start.board, "/battery").c_str());
    TEST_ASSERT_EQUAL_STRING("-70", kept(start.board, "/rssi").c_str());

    // And the command reset went out without the retain flag
    TEST_ASSERT_TRUE(start.board.published("/command", "0"));
    TEST_ASSERT_EQUAL_STRING("", start.board.mqtt.retained.c_str());
}

void test_battery_and_signal_are_published_only_when_this_session_measured_them() {
    const struct {
        bool heard;
        size_t signals;
        const char *line;
    } cases[] = {
        {false, 0, "event=result_published state=timeout battery=unknown rssi=unknown"},
        {true, 1, "event=result_published state=timeout battery=unknown rssi=-91"},
    };
    for (const auto &expected : cases) {
        // Given a bridge that knows both values from its boot session
        SessionStart start;

        // When the lock is not heard any more, or is heard but takes no connection
        start.board.lock.inRange = expected.heard;
        start.board.lock.acceptsConnections = false;
        start.board.lock.rssi = -91;
        start.board.mqtt.receive("1");
        start.finish();

        // Then no old value is published as if it were new
        TEST_ASSERT_EQUAL_STRING("timeout", kept(start.board, "/state").c_str());
        TEST_ASSERT_EQUAL(0, start.board.publishedOn("/battery").size());
        TEST_ASSERT_EQUAL(expected.signals, start.board.publishedOn("/rssi").size());
        TEST_ASSERT_TRUE_MESSAGE(start.log.contains(expected.line), expected.line);
    }
}

// Breaks the connection once, right after the bridge has published this message.
void breakConnectionAfter(SessionStart &start, const std::string &suffix, const std::string &message, bool wifiDrops) {
    bool broken = false;
    start.board.alsoWhileWaiting = [&start, suffix, message, wifiDrops, broken]() mutable {
        if (broken || !start.board.published(suffix, message))
            return;
        broken = true;
        if (wifiDrops)
            start.board.wifi.dropConnection();
        else
            start.board.mqtt.dropSession();
    };
}

void test_a_result_whose_connection_breaks_is_published_after_the_reconnect() {
    for (bool wifiDrops : {false, true}) {
        // Given a lock session that has started, and a status request behind it
        SessionStart start;
        start.board.mqtt.receive("3");
        start.run(SessionStart::STEPS, [&] { start.board.mqtt.receive("1"); });
        start.forgetThePast();

        // When the connection breaks between the state and the rest of the result
        breakConnectionAfter(start, "/state", "locked", wifiDrops);
        start.finish();

        // Then the whole result is published after the reconnect, before the next command starts
        std::vector<std::string> lines;
        for (const LogCapture::Entry &entry : start.log.entries)
            lines.push_back(entry.line);
        assertInOrder(lines, {
            "event=published topic=home/door/state value=locked",
            "event=publish_failed topic=home/door/task value=waiting",
            "event=connected",
            "event=published topic=home/door/state value=locked",
            "event=published topic=home/door/task value=waiting",
            "event=published topic=home/door/battery value=true",
            "event=result_published state=locked",
            "event=session_started command=status",
        });

        // And each of the two sessions counts as published once
        TEST_ASSERT_EQUAL(2, start.log.count("event=result_published"));
    }
}

void test_a_result_that_a_live_connection_refuses_does_not_block_the_next_command() {
    // Given a bridge in a status session, and a connection that then refuses every message
    SessionStart start;
    start.board.mqtt.receive("1");
    start.run(0, nullptr);
    start.board.mqtt.refusesPublish = true;
    start.finish();
    TEST_ASSERT_TRUE(start.log.contains("level=warning area=MQTT event=publish_failed topic=home/door/state value=unlocked"));

    // When the connection takes messages again and "lock" arrives
    start.board.mqtt.refusesPublish = false;
    start.board.mqtt.published.clear();
    start.board.mqtt.receive("3");
    start.finish();

    // Then it runs, and the refused result does not come later
    TEST_ASSERT_EQUAL_STRING("status lock", start.sessions().c_str());
    const std::vector<std::string> expected = {"locked"};
    TEST_ASSERT_TRUE(expected == start.board.publishedOn("/state"));
}

void test_the_restart_after_a_stuck_link_waits_until_the_result_is_taken_or_refused() {
    for (bool refused : {false, true}) {
        // Given a status session whose Bluetooth link never closes
        SessionStart start;
        start.board.radio.linkChecksUntilClosed = -1;
        start.board.mqtt.receive("1");
        start.run(0, nullptr);

        // When the connection breaks while the result is sent, or stays up and refuses it
        start.board.mqtt.refusesPublish = refused;
        if (!refused)
            breakConnectionAfter(start, "/state", "unlocked", false);
        bool restarted = false;
        try {
            start.finish();
        } catch (const BoardRestarted &) {
            restarted = true;
        }

        // Then the board restarts, but only after the broker has the whole result, if it can have it
        TEST_ASSERT_TRUE(restarted);
        TEST_ASSERT_EQUAL_STRING(refused ? "working" : "waiting", kept(start.board, "/task").c_str());
        TEST_ASSERT_EQUAL(refused ? 0 : 1, start.log.count("event=result_published"));
    }
}

void test_a_connection_that_breaks_while_the_result_is_sent_is_a_warning() {
    const struct {
        bool wifiDrops;
        const char *line;
    } cases[] = {
        {false, "level=warning area=MQTT event=connection_lost"},
        {true, "level=warning area=WiFi event=connection_lost"},
    };
    for (const auto &expected : cases) {
        // Given a bridge in a status session
        SessionStart start;
        start.board.mqtt.receive("1");
        start.run(0, nullptr);

        // When the connection breaks between the state and the rest of the result
        breakConnectionAfter(start, "/state", "unlocked", expected.wifiDrops);
        start.finish();

        // Then the loss is a warning, as it is for an idle bridge
        TEST_ASSERT_EQUAL_MESSAGE(1, start.log.count(expected.line), expected.line);
    }
}

const uint32_t MINUTE_MS = 60 * SECOND_MS;
const uint8_t CONNECTION_REQUEST = 0x02; // the type of a message to the lock
const uint8_t STATUS_REQUEST = 0x82;
const uint8_t MOVEMENT = 0x87;

// How many messages of this type the lock has received.
int messagesTo(const FakeSmartLock &lock, uint8_t type) {
    int messages = 0;
    for (const std::string &message : lock.receivedMessages)
        if (static_cast<uint8_t>(message[0]) == type)
            messages++;
    return messages;
}

void test_the_lock_is_checked_60_minutes_after_the_end_of_any_session_with_a_clear_answer() {
    for (const char *command : {"1", "3"}) {
        // Given a bridge without Home Assistant whose last session has just ended, and a lock turned by hand
        SessionStart start(FakeSmartLock::STATUS_LOCKED);
        start.board.mqtt.receive(command);
        start.run(0, nullptr);
        start.board.runUntil([&] { return start.board.wifi.enabled; });
        const uint32_t endedAt = start.board.clock.millis();
        start.finish();
        start.forgetThePast();
        start.board.lock.receivedMessages.clear();
        start.board.lock.lockStatus = FakeSmartLock::STATUS_OPEN;

        // When 60 minutes have passed since then
        start.board.clock.advance(endedAt + 60 * MINUTE_MS - SECOND_MS - start.board.clock.millis());
        start.board.runUntil([&] { return !start.board.wifi.enabled; }, 800);
        TEST_ASSERT_EQUAL_STRING("", start.sessions().c_str());
        start.board.runUntil([&] { return !start.board.wifi.enabled; }, 3 * SECOND_MS);
        start.finish();

        // Then one status session brings the new state, and the lock got nothing but a status request
        TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
        TEST_ASSERT_EQUAL(1, messagesTo(start.board.lock, STATUS_REQUEST));
        TEST_ASSERT_EQUAL(0, messagesTo(start.board.lock, MOVEMENT));
        const std::vector<std::string> expected = {"open"};
        TEST_ASSERT_TRUE(expected == start.board.publishedOn("/lock_state"));
    }
}

// An idle bridge whose regular check is due, or a retry when it has lost track of the state of the lock.
struct CheckStart : SessionStart {
    explicit CheckStart(uint8_t lockStatus, bool stateKnown = true) : SessionStart(lockStatus) {
        if (!stateKnown)
            bootWithUnknownLockState(board); // boots once more, with the lock out of range
        finish();
        forgetThePast();
        board.lock.receivedMessages.clear();
        board.clock.advance(60 * MINUTE_MS);
    }
};

void test_a_command_that_arrives_before_wifi_goes_off_takes_the_place_of_a_check() {
    const std::pair<const char *, const char *> commands[] = {{"1", "status"}, {"2", "unlock"}, {"3", "lock"},
                                                              {"4", "open"},   {"5", "toggle"}, {"6", "pair"}};
    for (const auto &command : commands) {
        for (int step = 1; step <= SessionStart::STEPS; step++) {
            // Given an idle bridge that starts a check
            CheckStart start(FakeSmartLock::STATUS_LOCKED);

            // When a command arrives in one of the steps before WiFi goes off
            start.run(step, [&] { start.board.mqtt.receive(command.first); });
            start.finish();

            // Then only the command runs, and the next check waits for its time
            TEST_ASSERT_EQUAL_STRING(command.second, start.sessions().c_str());
        }
    }
}

void test_a_toggle_that_takes_the_place_of_a_check_moves_nothing_before_a_clear_answer() {
    const struct {
        uint8_t lockStatus;
        bool inRange;
        const char *sessions;
        uint8_t after;
    } cases[] = {
        {FakeSmartLock::STATUS_LOCKED, true, "status toggle", FakeSmartLock::STATUS_UNLOCKED},
        {FakeSmartLock::STATUS_UNLOCKED, true, "status toggle", FakeSmartLock::STATUS_LOCKED},
        {FakeSmartLock::STATUS_OPEN, true, "status toggle", FakeSmartLock::STATUS_LOCKED},
        {0, true, "status", 0}, // in range, but it does not know its state
        {1, true, "status", 1}, // moving
        {FakeSmartLock::STATUS_LOCKED, false, "status", FakeSmartLock::STATUS_LOCKED},
    };
    for (const auto &expected : cases) {
        for (int step = 1; step <= SessionStart::STEPS; step++) {
            // Given a bridge that lost track of the lock state and starts a check
            CheckStart start(expected.lockStatus, false);
            start.board.lock.inRange = expected.inRange;

            // When "toggle" arrives in one of the steps before WiFi goes off
            start.run(step, [&] { start.board.mqtt.receive("5"); });
            start.board.runUntil([&] { return start.board.wifi.enabled; });

            // Then this session only asks for the state
            TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
            TEST_ASSERT_EQUAL(0, messagesTo(start.board.lock, MOVEMENT));

            // And the lock moves only when it gave a clear answer, away from that state
            start.finish();
            TEST_ASSERT_EQUAL_STRING(expected.sessions, start.sessions().c_str());
            TEST_ASSERT_EQUAL(expected.lockStatus == expected.after ? 0 : 1, messagesTo(start.board.lock, MOVEMENT));
            TEST_ASSERT_EQUAL(expected.after, start.board.lock.lockStatus);
        }
    }
}

void test_what_arrives_together_before_wifi_goes_off_leaves_no_check_behind() {
    const struct {
        std::vector<std::string> commands;
        const char *stateKnown; // the sessions
        const char *stateUnknown;
    } cases[] = {
        {{"1", "1"}, "status", "status"},
        {{"4", "4"}, "open", "open"},
        {{"5", "5"}, "status", "status"}, // cancelled
        {{"5", "5", "5"}, "status toggle", "status toggle"},
        {{"1", "5"}, "status toggle", "status toggle"},
        {{"5", "1"}, "toggle status", "status toggle status"},
        {{"5", "3"}, "toggle lock", "status toggle lock"},
        {{"3", "5"}, "lock toggle", "lock toggle"},
        {{"0", "", "x"}, "status", "status"}, // no command, so the check itself
    };
    for (const auto &expected : cases) {
        for (bool stateKnown : {true, false}) {
            // Given an idle bridge that starts a check
            CheckStart start(FakeSmartLock::STATUS_LOCKED, stateKnown);

            // When several messages arrive in the last step before WiFi goes off
            start.run(SessionStart::STEPS, [&] {
                for (const std::string &command : expected.commands)
                    start.board.mqtt.receive(command);
            });
            start.finish();

            // Then they run as they would without the check
            TEST_ASSERT_EQUAL_STRING(stateKnown ? expected.stateKnown : expected.stateUnknown, start.sessions().c_str());
        }
    }
}

void test_a_command_that_the_broker_kept_does_not_take_the_place_of_a_check() {
    // Given an idle bridge that starts a check
    CheckStart start(FakeSmartLock::STATUS_LOCKED);

    // When an "open" that the broker had kept arrives before WiFi goes off
    start.run(SessionStart::STEPS, [&] { start.board.mqtt.incoming.push_back({"4", true}); });
    start.finish();

    // Then the check runs and the door stays closed
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
    TEST_ASSERT_EQUAL(0, messagesTo(start.board.lock, MOVEMENT));
}

void test_a_check_waits_until_the_bridge_is_connected() {
    for (bool wifiDrops : {false, true}) {
        for (bool stateKnown : {true, false}) { // without it a retry is due
            // Given a bridge that loses WiFi or the broker when a check is due
            CheckStart start(FakeSmartLock::STATUS_LOCKED, stateKnown);
            if (wifiDrops)
                start.board.wifi.dropConnection();
            else
                start.board.mqtt.dropSession();
            start.board.mqtt.connectFailures = 2;
            const int attempts = start.board.mqtt.connectAttempts;

            // When it gets its connections back
            start.board.runUntil([&] { return !start.board.wifi.enabled; });

            // Then the check starts only behind the last attempt
            TEST_ASSERT_EQUAL(attempts + 3, start.board.mqtt.connectAttempts);
            start.finish();
            TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
        }
    }
}

void test_a_check_waits_until_every_message_is_read() {
    for (bool stateKnown : {true, false}) { // without it a retry is due
        // Given an idle bridge for which a check is due, and a "lock" behind more messages than one pass reads
        CheckStart start(FakeSmartLock::STATUS_UNLOCKED, stateKnown);
        for (int i = 0; i < 100; i++)
            start.board.mqtt.receive("0");
        start.board.mqtt.receive("3");

        // When the bridge goes on
        start.finish();

        // Then "lock" is not lost, and no check ran in front of it
        TEST_ASSERT_EQUAL_STRING("lock", start.sessions().c_str());
    }
}

void test_the_watchdog_is_fed_before_a_check_looks_for_commands() {
    // Given an idle bridge for which a check is due, and a read that took 15 seconds
    CheckStart start(FakeSmartLock::STATUS_LOCKED);
    std::vector<uint32_t> unfedMs;
    start.board.mqtt.onMessage = [&](const std::string &, bool) {
        unfedMs.push_back(start.board.board.unfedMs());
        start.board.clock.advance(unfedMs.size() == 1 ? 15 * SECOND_MS : 0);
    };
    start.board.mqtt.receive("0");
    start.board.mqtt.receive("0");

    // When the bridge looks for a command before it starts the check
    start.run(0, nullptr);

    // Then the watchdog has its full period for that
    TEST_ASSERT_EQUAL_UINT32(0, unfedMs.at(1));
}

void test_a_connection_that_ends_while_a_check_looks_for_commands_comes_back_first() {
    // Given an idle bridge for which a check is due, with two messages to read in front of it
    CheckStart start(FakeSmartLock::STATUS_LOCKED);
    int messages = 0;
    start.board.mqtt.onMessage = [&](const std::string &, bool) {
        if (++messages == 2)
            start.board.mqtt.dropSession();
    };
    start.board.mqtt.receive("0");
    start.board.mqtt.receive("0");
    const int attempts = start.board.mqtt.connectAttempts;

    // When the connection ends with the second one
    start.board.runUntil([&] { return !start.board.wifi.enabled; });

    // Then the bridge connects again before it starts the check
    TEST_ASSERT_EQUAL(attempts + 1, start.board.mqtt.connectAttempts);
    start.finish();
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
}

void test_the_interval_is_right_when_the_clock_wraps() {
    // Given a bridge whose last session ends 30 minutes before its clock starts again at 0
    SessionStart start;
    start.board.clock.advance(UINT32_MAX - 30 * MINUTE_MS - start.board.clock.millis());
    start.board.startedAt = start.board.clock.millis();
    start.finish();
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
    start.forgetThePast();

    // When 50 minutes pass, and then another 15
    start.board.clock.advance(50 * MINUTE_MS);
    start.finish();
    const std::string tooEarly = start.sessions();
    start.board.clock.advance(15 * MINUTE_MS);
    start.finish();

    // Then the check comes only behind the whole interval, and once
    TEST_ASSERT_EQUAL_STRING("", tooEarly.c_str());
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
}

// What the compiler says about the settings header with these macros; empty when it builds.
std::string compileSettingsWith(const std::string &macros) {
    return compilerOutput(macros + " lib/Bridge/BridgeSettings.h");
}

void test_an_interval_that_is_not_allowed_fails_the_build_with_a_clear_message() {
    for (const char *minutes : {"-5", "1", "4", "10081", "4294967356", "0.5", "60.5"})
        TEST_ASSERT_TRUE_MESSAGE(compileSettingsWith(std::string("-DSTATUS_CHECK_INTERVAL_MIN=") + minutes)
                                         .find("STATUS_CHECK_INTERVAL_MIN must be 0") != std::string::npos,
                                 minutes);
}

void test_an_allowed_interval_and_no_interval_build() {
    for (const char *macro : {"", "-DSTATUS_CHECK_INTERVAL_MIN=0", "-DSTATUS_CHECK_INTERVAL_MIN=5",
                              "-DSTATUS_CHECK_INTERVAL_MIN=10080"})
        TEST_ASSERT_EQUAL_STRING("", compileSettingsWith(macro).c_str());
}

void test_the_interval_is_60_minutes_by_default() {
    TEST_ASSERT_EQUAL(60, STATUS_CHECK_INTERVAL_MIN);
}

void test_the_interval_can_be_set_and_0_switches_the_checks_off() {
    for (uint32_t minutes : {0, 5, 10080}) {
        // Given a booted bridge with this interval
        LogCapture log;
        BridgeOnFakeBoard board("", {}, minutes);
        board.bridge.begin();
        board.runUntil([&] { return board.published("/task", "waiting"); });
        const auto pass = [&](uint32_t ms) {
            board.clock.advance(ms);
            board.startedAt = board.clock.millis();
            board.runUntil([] { return false; }, 100 * SECOND_MS);
        };

        // When its time is almost over, or a week when it has none, and then over
        pass((minutes ? minutes : 10080) * MINUTE_MS - 3 * MINUTE_MS);
        const int early = log.count("event=session_started");
        pass(3 * MINUTE_MS);

        // Then the request at boot is followed by one check, or by none at 0
        TEST_ASSERT_EQUAL(1, early);
        TEST_ASSERT_EQUAL(minutes ? 2 : 1, log.count("event=session_started"));
    }
}

// How the lock fails to give a clear answer.
void outOfReach(FakeSmartLock &lock) { lock.inRange = false; }
void keepsItsAnswers(FakeSmartLock &lock) { lock.statusInfoAnswersToLose = 1000; } // but it moves
void doesNotKnowItsState(FakeSmartLock &lock) { lock.lockStatus = 0; }
void keepsMoving(FakeSmartLock &lock) { lock.lockStatus = 1; }

void answersAgain(FakeSmartLock &lock) {
    lock.inRange = true;
    lock.statusInfoAnswersToLose = 0;
}

// A bridge whose session for a command has just ended without a clear answer.
struct FailedSession : SessionStart {
    uint32_t endedAt = 0; // the last session

    explicit FailedSession(const std::string &command, void (*fail)(FakeSmartLock &) = outOfReach,
                           uint8_t lockStatus = FakeSmartLock::STATUS_LOCKED,
                           uint32_t statusCheckIntervalMin = STATUS_CHECK_INTERVAL_MIN)
        : SessionStart(lockStatus, statusCheckIntervalMin) {
        fail(board.lock);
        runSessionFor(command);
    }

    // The same after the status request at boot, for a lock that is out of reach.
    explicit FailedSession(uint32_t statusCheckIntervalMin)
        : SessionStart(FakeSmartLock::STATUS_LOCKED, statusCheckIntervalMin, outOfReach),
          endedAt(board.radio.poweredOffAt) {} // two seconds before its end

    // Returns at the moment when the session has ended.
    void runSessionFor(const std::string &command) {
        board.mqtt.receive(command);
        run(0, nullptr);
        waitForTheEnd();
    }

    void waitForTheEnd() {
        board.runUntil([&] { return board.wifi.enabled; });
        endedAt = board.clock.millis();
        forgetThePast();
        board.lock.receivedMessages.clear();
    }

    // Lets the time pass. Returns how many whole minutes lay between the sessions: from the end of one to the
    // start of the next, oldest first, separated by spaces.
    std::string minutesBetweenSessions(uint32_t ms) {
        std::string minutes;
        const uint32_t start = board.clock.millis();
        board.startedAt = start;
        while (board.clock.millis() - start < ms) {
            const bool wasOn = board.wifi.enabled;
            board.runUntil([] { return false; }, 10);
            if (wasOn && !board.wifi.enabled)
                minutes += (minutes.empty() ? "" : " ") + std::to_string((board.clock.millis() - endedAt) / MINUTE_MS);
            else if (!wasOn && board.wifi.enabled)
                endedAt = board.clock.millis();
            else if (wasOn)
                board.clock.advance(SECOND_MS);
        }
        return minutes;
    }
};

// Lets this movement fail, and the lock answer again in the first or in the second retry.
void assertRetriesOnlyAskForTheStatus(const char *command) {
    for (auto fail : {outOfReach, keepsItsAnswers}) {
        for (int answeredRetry : {1, 2}) {
            // Given a movement that got no answer
            FailedSession start(command, fail);
            const uint8_t lockStatus = start.board.lock.lockStatus;

            // When the lock answers again
            std::string minutes = answeredRetry == 2 ? start.minutesBetweenSessions(8 * MINUTE_MS) + " " : "";
            answersAgain(start.board.lock);
            minutes += start.minutesBetweenSessions(75 * MINUTE_MS);

            // Then the clear answer ends the retries
            TEST_ASSERT_EQUAL_STRING(answeredRetry == 1 ? "5 60" : "5 5 60", minutes.c_str());

            // And nothing but status requests has reached the lock, also after that answer
            for (const std::string &message : start.board.lock.receivedMessages)
                TEST_ASSERT_TRUE(static_cast<uint8_t>(message[0]) == CONNECTION_REQUEST ||
                                 static_cast<uint8_t>(message[0]) == STATUS_REQUEST);
            TEST_ASSERT_GREATER_OR_EQUAL(2, messagesTo(start.board.lock, STATUS_REQUEST));
            TEST_ASSERT_EQUAL(lockStatus, start.board.lock.lockStatus);
            TEST_ASSERT_TRUE(start.board.published("/lock_state", lockStatusName(lockStatus)));
        }
    }
}

void test_the_retries_after_a_failed_lock_only_ask_for_the_status() { assertRetriesOnlyAskForTheStatus("3"); }
void test_the_retries_after_a_failed_unlock_only_ask_for_the_status() { assertRetriesOnlyAskForTheStatus("2"); }
void test_the_retries_after_a_failed_open_only_ask_for_the_status() { assertRetriesOnlyAskForTheStatus("4"); }
void test_the_retries_after_a_failed_toggle_only_ask_for_the_status() { assertRetriesOnlyAskForTheStatus("5"); }

void test_a_toggle_that_takes_the_place_of_a_retry_moves_nothing_before_a_clear_answer() {
    const struct {
        uint8_t lockStatus;
        bool inRange;
        const char *sessions;
        uint8_t after;
    } cases[] = {
        {FakeSmartLock::STATUS_LOCKED, true, "status toggle", FakeSmartLock::STATUS_UNLOCKED},
        {FakeSmartLock::STATUS_UNLOCKED, true, "status toggle", FakeSmartLock::STATUS_LOCKED},
        {FakeSmartLock::STATUS_OPEN, true, "status toggle", FakeSmartLock::STATUS_LOCKED},
        {0, true, "status", 0}, // in range, but it does not know its state
        {1, true, "status", 1}, // moving
        {FakeSmartLock::STATUS_LOCKED, false, "status", FakeSmartLock::STATUS_LOCKED},
    };
    for (const char *failedCommand : {"2", "3", "4", "5"}) {
        for (const auto &expected : cases) {
            for (int step = 1; step <= SessionStart::STEPS; step++) {
                // Given a bridge that starts a retry after a failed movement
                FailedSession start(failedCommand);
                start.board.lock.lockStatus = expected.lockStatus;
                start.board.lock.inRange = expected.inRange;
                start.finish();
                start.board.clock.advance(5 * MINUTE_MS);

                // When "toggle" arrives in one of the steps before WiFi goes off
                start.run(step, [&] { start.board.mqtt.receive("5"); });
                start.board.runUntil([&] { return start.board.wifi.enabled; });

                // Then this session only asks for the state
                TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
                TEST_ASSERT_EQUAL(0, messagesTo(start.board.lock, MOVEMENT));

                // And the lock moves only when it gave a clear answer, away from that state
                start.finish();
                TEST_ASSERT_EQUAL_STRING(expected.sessions, start.sessions().c_str());
                TEST_ASSERT_EQUAL(expected.lockStatus == expected.after ? 0 : 1, messagesTo(start.board.lock, MOVEMENT));
                TEST_ASSERT_EQUAL(expected.after, start.board.lock.lockStatus);
            }
        }
    }
}

void test_the_status_is_asked_for_twice_more_after_any_session_without_a_clear_answer() {
    const std::pair<const char *, void (*)(FakeSmartLock &)> cases[] = {
        {"1", outOfReach}, {"2", outOfReach}, {"3", outOfReach},          {"4", outOfReach}, {"5", outOfReach},
        {"6", outOfReach}, {"1", keepsMoving}, {"1", doesNotKnowItsState}, {"3", keepsItsAnswers}};
    for (const auto &failed : cases) {
        // Given a session that has just ended without a clear answer
        FailedSession start(failed.first, failed.second);

        // When the lock gives no clear answer later either
        // Then two retries follow, then the regular check, which fails too and starts a series of its own
        TEST_ASSERT_EQUAL_STRING("5 5 60 5 5", start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
    }
}

void test_the_status_is_asked_for_twice_more_after_a_boot_without_a_clear_answer() {
    // Given a bridge whose request at boot has just ended without an answer
    FailedSession start(STATUS_CHECK_INTERVAL_MIN);

    // When the lock stays out of reach, then that request is followed like any other session
    TEST_ASSERT_EQUAL_STRING("5 5 60 5 5", start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
}

void test_a_new_command_replaces_a_waiting_retry() {
    for (const char *command : {"1", "2", "3", "4", "5", "6"}) {
        for (uint32_t waitedMin : {3, 9}) { // in front of the first and of the second retry
            for (bool answers : {false, true}) {
                // Given a bridge that waits for a retry
                FailedSession start("3");
                TEST_ASSERT_EQUAL_STRING(waitedMin == 3 ? "" : "5",
                                         start.minutesBetweenSessions(waitedMin * MINUTE_MS).c_str());

                // When a new command runs
                if (answers)
                    answersAgain(start.board.lock);
                start.runSessionFor(command);
                if (answers && *command == '5') { // it has only asked for the state so far
                    start.board.runUntil([&] { return !start.board.wifi.enabled; });
                    start.waitForTheEnd();
                }

                // Then no retry of the old series is left: a clear answer ends it, and any other starts a new one
                const bool clear = answers && *command != '6'; // pair never gets an answer
                TEST_ASSERT_EQUAL_STRING(clear ? "60" : answers ? "5 60" : "5 5 60 5 5",
                                         start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
            }
        }
    }
}

void test_only_a_command_that_takes_the_place_of_a_retry_has_retries_of_its_own() {
    const struct {
        std::vector<std::pair<std::string, bool>> messages; // true: the broker had kept it
        const char *minutes;
    } cases[] = {
        {{{"1", false}}, "5 5 60 5 5"},
        {{{"3", false}}, "5 5 60 5 5"},
        {{{"5", false}}, "5 5 60 5 5"},
        {{{"5", false}, {"5", false}}, "5 5 60 5 5"}, // cancelled: a status request is left
        {{}, "5 60 5 5"},
        {{{"0", false}, {"", false}, {"x", false}}, "5 60 5 5"},
        {{{"4", true}}, "5 60 5 5"},
    };
    for (const auto &arriving : cases) {
        // Given a bridge that starts the first retry, and a lock that still does not answer
        FailedSession start("3");
        start.finish();
        start.board.clock.advance(5 * MINUTE_MS);

        // When these messages arrive in the last step before WiFi goes off
        start.run(SessionStart::STEPS, [&] {
            for (const auto &message : arriving.messages)
                start.board.mqtt.incoming.push_back({message.first, message.second});
        });
        start.waitForTheEnd();

        // Then the series goes on, or a command has started a new one
        TEST_ASSERT_EQUAL_STRING(arriving.minutes, start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
    }
}

void test_a_command_that_is_dropped_as_too_old_changes_no_retries() {
    for (bool answered : {true, false}) {
        // Given a last session with or without a clear answer, and then a "lock" that gets too old
        FailedSession start("1", answered ? answersAgain : outOfReach);
        start.board.bridge.onMqttMessage("3");
        start.board.clock.advance(61 * SECOND_MS);

        // When time passes
        const std::string minutes = start.minutesBetweenSessions(100 * MINUTE_MS);

        // Then the dropped command has started nothing, and has not touched the series that was waiting
        TEST_ASSERT_EQUAL_STRING(answered ? "60" : "5 5 60 5 5", minutes.c_str());
        TEST_ASSERT_EQUAL(1, start.log.count("event=command_dropped command=lock reason=too_old"));
    }
}

void test_interval_0_switches_the_retries_off_too() {
    for (const char *command : {"1", "2", "3", "4", "5", "6"}) {
        // Given a bridge with the interval 0, and a session without an answer
        FailedSession start(command, outOfReach, FakeSmartLock::STATUS_LOCKED, 0);

        // When a day passes, then the bridge never contacts the lock by itself
        TEST_ASSERT_EQUAL_STRING("", start.minutesBetweenSessions(23 * 60 * MINUTE_MS).c_str());
    }

    // And neither after a request at boot without an answer
    TEST_ASSERT_EQUAL_STRING("", FailedSession(0).minutesBetweenSessions(23 * 60 * MINUTE_MS).c_str());
}

void test_an_interval_of_5_minutes_keeps_checks_and_retries_apart() {
    // Given the shortest interval, and a session without an answer
    FailedSession start("3", outOfReach, FakeSmartLock::STATUS_LOCKED, 5);

    // When the lock answers again after four more sessions
    std::string minutes = start.minutesBetweenSessions(27 * MINUTE_MS);
    answersAgain(start.board.lock);
    minutes += " " + start.minutesBetweenSessions(12 * MINUTE_MS);

    // Then every session comes 5 minutes after the one before it
    TEST_ASSERT_EQUAL_STRING("5 5 5 5 5 5", minutes.c_str());

    // And the log tells two retries after each failure, and only checks after a clear answer
    std::string due;
    for (const LogCapture::Entry &entry : start.log.entries)
        for (const char *kind : {"retry", "check"})
            if (entry.line == std::string("level=info area=Command event=status_") + kind + "_due")
                due += std::string(due.empty() ? "" : " ") + kind;
    TEST_ASSERT_EQUAL_STRING("retry retry check retry retry check", due.c_str());
}

void test_the_retries_are_right_when_the_clock_wraps() {
    for (uint32_t minutesBefore : {2, 8}) { // in the first and in the second wait
        // Given a session without an answer that ends this long before the clock starts again at 0
        FailedSession start("3");
        start.board.clock.advance(UINT32_MAX - (minutesBefore * MINUTE_MS + 195 * SECOND_MS) - start.board.clock.millis());
        start.board.startedAt = start.board.clock.millis();
        start.finish(); // the check that is due now
        start.runSessionFor("3");

        // When the clock has wrapped, then the waits are as long as ever
        TEST_ASSERT_EQUAL_STRING("5 5 60 5 5", start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
        TEST_ASSERT_LESS_THAN_UINT32(110 * MINUTE_MS, start.board.clock.millis());
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_boot_publishes_the_lock_state_battery_and_signal);
    RUN_TEST(test_boot_publishes_a_good_battery_when_other_status_flags_are_set);
    RUN_TEST(test_boot_publishes_a_low_battery_when_other_status_flags_are_set);
    RUN_TEST(test_boot_publishes_an_rssi_of_minus_100_untruncated);
    RUN_TEST(test_lock_command_locks_the_lock_and_publishes_locked);
    RUN_TEST(test_command_clears_the_command_topic_before_it_runs);
    RUN_TEST(test_wifi_is_off_while_the_bridge_talks_to_the_lock);
    RUN_TEST(test_after_a_command_ble_is_off_and_wifi_is_back_on);
    RUN_TEST(test_lock_out_of_range_is_published_as_timeout);
    RUN_TEST(test_command_that_timed_out_does_not_run_when_the_lock_is_back_in_range);
    RUN_TEST(test_after_a_timeout_the_lock_connection_is_idle_and_no_longer_driven);
    RUN_TEST(test_command_after_a_timeout_starts_a_fresh_connection);
    RUN_TEST(test_toggle_with_unknown_state_unlocks_a_locked_lock);
    RUN_TEST(test_toggle_with_unknown_state_locks_an_unlocked_lock);
    RUN_TEST(test_toggle_with_unknown_state_locks_an_open_door);
    RUN_TEST(test_toggle_with_unknown_state_that_stays_unknown_publishes_the_outcome_after_one_timeout);
    RUN_TEST(test_toggle_while_the_lock_is_moving_sends_no_command_and_publishes_moving_promptly);
    RUN_TEST(test_toggle_with_known_state_unlocks_a_locked_lock);
    RUN_TEST(test_boot_restarts_the_board_when_wifi_never_connects);
    RUN_TEST(test_wifi_loss_that_never_recovers_restarts_the_board_without_a_watchdog_reset);
    RUN_TEST(test_wifi_outage_longer_than_the_watchdog_period_is_survived);
    RUN_TEST(test_mqtt_reconnect_retries_are_paced_and_keep_the_watchdog_fed);
    RUN_TEST(test_mqtt_retries_back_off_from_5_seconds_up_to_60_seconds);
    RUN_TEST(test_mqtt_backoff_starts_over_after_a_successful_connect);
    RUN_TEST(test_mqtt_failure_is_logged_in_plain_words);
    RUN_TEST(test_mqtt_failure_to_reach_the_broker_is_logged_as_a_network_problem);
    RUN_TEST(test_wifi_loss_during_mqtt_retries_returns_to_the_wifi_reconnect);
    RUN_TEST(test_wifi_loss_during_mqtt_retries_at_boot_returns_to_the_wifi_connect);
    RUN_TEST(test_broker_down_for_30_minutes_with_wifi_up_restarts_the_board);
    RUN_TEST(test_broker_down_at_boot_for_30_minutes_restarts_the_board);
    RUN_TEST(test_broker_outage_shorter_than_30_minutes_does_not_restart_the_board);
    RUN_TEST(test_start_after_a_watchdog_reset_is_logged_as_a_warning_with_the_reason);
    RUN_TEST(test_start_after_power_on_is_logged_at_info);
    RUN_TEST(test_failed_wifi_join_logs_the_reason_before_the_restart);
    RUN_TEST(test_wifi_join_check_is_logged_every_5_seconds);
    RUN_TEST(test_commands_arriving_back_to_back_all_run_in_order_and_each_result_is_published);
    RUN_TEST(test_status_request_right_after_a_lock_command_does_not_swallow_the_lock_command);
    RUN_TEST(test_command_arriving_while_the_lock_is_being_talked_to_runs_after_it);
    RUN_TEST(test_identical_commands_waiting_back_to_back_are_answered_once);
    RUN_TEST(test_radio_is_powered_off_once_a_slow_link_has_closed);
    RUN_TEST(test_link_that_never_closes_is_powered_off_anyway_and_restarts_the_board_after_the_result_is_published);
    RUN_TEST(test_the_wait_for_the_link_to_close_is_bounded_and_keeps_the_watchdog_fed);
    RUN_TEST(test_own_command_reset_coming_back_is_one_debug_line);
    RUN_TEST(test_unknown_payload_is_a_warning_that_never_shows_the_payload);
    RUN_TEST(test_received_and_merged_commands_are_logged_by_name);
    RUN_TEST(test_toggle_without_a_known_state_says_why_nothing_was_toggled);
    RUN_TEST(test_reconnect_after_a_session_is_not_a_warning);
    RUN_TEST(test_connections_lost_while_idle_are_warnings);
    RUN_TEST(test_messages_the_broker_connection_refuses_are_logged_as_failures);
    RUN_TEST(test_accepted_messages_are_logged_with_topic_and_value);
    RUN_TEST(test_a_lock_that_gives_no_final_answer_is_a_failure_in_the_log);
    RUN_TEST(test_pair_command_says_that_pairing_is_not_supported);
    RUN_TEST(test_a_status_session_can_be_followed_at_info);
    RUN_TEST(test_no_log_line_at_any_level_shows_a_key);
    RUN_TEST(test_the_key_check_notices_a_key);
    RUN_TEST(test_the_boot_lines_are_delivered_before_the_first_lock_session);
    RUN_TEST(test_an_idle_bridge_delivers_at_most_once_per_second);
    RUN_TEST(test_no_delivery_during_a_lock_session_or_before_its_result_is_published);
    RUN_TEST(test_no_delivery_between_two_waiting_commands);
    RUN_TEST(test_no_delivery_while_a_command_waits_unread_in_the_connection);
    RUN_TEST(test_the_boot_delivers_nothing_while_a_command_waits_unread);
    RUN_TEST(test_commands_that_arrive_during_the_boot_delivery_run_before_the_status_request);
    RUN_TEST(test_a_status_request_during_the_boot_delivery_is_merged_with_the_one_of_the_boot);
    RUN_TEST(test_all_commands_that_arrive_during_an_idle_delivery_run_in_order);
    RUN_TEST(test_lines_are_delivered_while_the_broker_is_unreachable);
    RUN_TEST(test_no_delivery_while_the_broker_is_unreachable_and_a_command_waits);
    RUN_TEST(test_the_watchdog_is_fed_right_before_and_after_a_delivery);
    RUN_TEST(test_the_server_can_be_looked_up_as_soon_as_wifi_has_joined);
    RUN_TEST(test_the_boot_waits_for_the_address_and_then_delivers);
    RUN_TEST(test_the_boot_waits_at_most_2_seconds_for_the_address);
    RUN_TEST(test_the_boot_does_not_wait_when_a_command_is_already_there);
    RUN_TEST(test_a_command_that_arrives_during_the_wait_ends_it);
    RUN_TEST(test_a_failed_tls_handshake_is_logged_with_its_code_and_text);
    RUN_TEST(test_a_tls_code_without_a_text_is_logged_as_the_library_reports_it);
    RUN_TEST(test_a_value_that_is_no_tls_error_of_this_attempt_is_not_logged);
    RUN_TEST(test_a_command_that_arrives_at_any_moment_before_wifi_goes_off_runs_once);
    RUN_TEST(test_all_commands_that_arrive_before_wifi_goes_off_are_read_and_run_in_order);
    RUN_TEST(test_a_command_that_has_arrived_runs_although_the_connection_ends_before_wifi_goes_off);
    RUN_TEST(test_a_repeated_open_before_wifi_goes_off_opens_the_door_once);
    RUN_TEST(test_a_second_toggle_before_wifi_goes_off_cancels_the_first);
    RUN_TEST(test_a_command_before_wifi_goes_off_runs_after_the_toggle_that_asked_for_the_status);
    RUN_TEST(test_the_own_command_reset_is_read_before_wifi_goes_off_and_starts_nothing);
    RUN_TEST(test_the_progress_adds_no_wait_before_wifi_goes_off);
    RUN_TEST(test_a_session_that_moves_nothing_shows_no_progress);
    RUN_TEST(test_a_toggle_shows_progress_only_in_the_session_that_moves_the_lock);
    RUN_TEST(test_the_watchdog_is_fed_right_before_the_first_read);
    RUN_TEST(test_the_watchdog_is_fed_right_before_the_last_read);
    RUN_TEST(test_a_command_sent_while_wifi_is_off_does_not_run_later);
    RUN_TEST(test_a_retained_command_runs_once_when_it_arrives_before_wifi_goes_off);
    RUN_TEST(test_the_kept_copy_of_a_command_that_ran_does_not_move_the_door_again);
    RUN_TEST(test_a_command_that_the_broker_kept_while_the_bridge_was_away_is_ignored_and_cleared);
    RUN_TEST(test_a_command_that_the_broker_kept_does_not_run_at_boot);
    RUN_TEST(test_a_kept_command_that_cannot_be_cleared_still_never_runs);
    RUN_TEST(test_a_fresh_command_that_crosses_with_the_clear_runs_once);
    RUN_TEST(test_a_kept_command_reset_is_left_alone);
    RUN_TEST(test_a_command_that_moves_the_lock_expires_after_60_seconds);
    RUN_TEST(test_an_expired_command_shows_no_progress);
    RUN_TEST(test_a_status_request_does_not_expire);
    RUN_TEST(test_a_merged_command_counts_from_its_last_repetition);
    RUN_TEST(test_the_age_is_right_when_the_clock_wraps);
    RUN_TEST(test_an_open_behind_a_session_without_an_answer_is_dropped);
    RUN_TEST(test_an_open_that_waited_for_the_broker_is_dropped);
    RUN_TEST(test_a_toggle_whose_status_session_took_too_long_moves_nothing);
    RUN_TEST(test_two_toggles_of_different_age_move_nothing);
    RUN_TEST(test_two_toggles_with_an_unknown_state_move_nothing);
    RUN_TEST(test_three_toggles_are_one);
    RUN_TEST(test_a_toggle_behind_an_expired_command_is_dropped_with_it);
    RUN_TEST(test_a_toggle_that_follows_a_fresh_command_survives_an_expired_one);
    RUN_TEST(test_the_broker_keeps_online_until_the_connection_breaks_and_offline_after_that);
    RUN_TEST(test_the_bridge_is_online_only_once_it_has_subscribed);
    RUN_TEST(test_a_connection_that_breaks_before_a_session_is_a_failure_until_the_bridge_is_back);
    RUN_TEST(test_a_bridge_whose_subscription_is_refused_is_not_online);
    RUN_TEST(test_a_lock_session_does_not_look_like_a_failure);
    RUN_TEST(test_the_broker_keeps_the_values_but_no_command);
    RUN_TEST(test_battery_and_signal_are_published_only_when_this_session_measured_them);
    RUN_TEST(test_a_result_whose_connection_breaks_is_published_after_the_reconnect);
    RUN_TEST(test_a_result_that_a_live_connection_refuses_does_not_block_the_next_command);
    RUN_TEST(test_the_restart_after_a_stuck_link_waits_until_the_result_is_taken_or_refused);
    RUN_TEST(test_a_connection_that_breaks_while_the_result_is_sent_is_a_warning);
    RUN_TEST(test_the_lock_is_checked_60_minutes_after_the_end_of_any_session_with_a_clear_answer);
    RUN_TEST(test_a_command_that_arrives_before_wifi_goes_off_takes_the_place_of_a_check);
    RUN_TEST(test_a_toggle_that_takes_the_place_of_a_check_moves_nothing_before_a_clear_answer);
    RUN_TEST(test_what_arrives_together_before_wifi_goes_off_leaves_no_check_behind);
    RUN_TEST(test_a_command_that_the_broker_kept_does_not_take_the_place_of_a_check);
    RUN_TEST(test_a_check_waits_until_the_bridge_is_connected);
    RUN_TEST(test_a_check_waits_until_every_message_is_read);
    RUN_TEST(test_the_watchdog_is_fed_before_a_check_looks_for_commands);
    RUN_TEST(test_a_connection_that_ends_while_a_check_looks_for_commands_comes_back_first);
    RUN_TEST(test_the_interval_is_right_when_the_clock_wraps);
    RUN_TEST(test_an_interval_that_is_not_allowed_fails_the_build_with_a_clear_message);
    RUN_TEST(test_an_allowed_interval_and_no_interval_build);
    RUN_TEST(test_the_interval_is_60_minutes_by_default);
    RUN_TEST(test_the_interval_can_be_set_and_0_switches_the_checks_off);
    RUN_TEST(test_the_retries_after_a_failed_lock_only_ask_for_the_status);
    RUN_TEST(test_the_retries_after_a_failed_unlock_only_ask_for_the_status);
    RUN_TEST(test_the_retries_after_a_failed_open_only_ask_for_the_status);
    RUN_TEST(test_the_retries_after_a_failed_toggle_only_ask_for_the_status);
    RUN_TEST(test_a_toggle_that_takes_the_place_of_a_retry_moves_nothing_before_a_clear_answer);
    RUN_TEST(test_the_status_is_asked_for_twice_more_after_any_session_without_a_clear_answer);
    RUN_TEST(test_the_status_is_asked_for_twice_more_after_a_boot_without_a_clear_answer);
    RUN_TEST(test_a_new_command_replaces_a_waiting_retry);
    RUN_TEST(test_only_a_command_that_takes_the_place_of_a_retry_has_retries_of_its_own);
    RUN_TEST(test_a_command_that_is_dropped_as_too_old_changes_no_retries);
    RUN_TEST(test_interval_0_switches_the_retries_off_too);
    RUN_TEST(test_an_interval_of_5_minutes_keeps_checks_and_retries_apart);
    RUN_TEST(test_the_retries_are_right_when_the_clock_wraps);
    return UNITY_END();
}
