#include <functional>
#include <string>
#include <unity.h>
#include "Bridge.h"
#include "FakeBoardServices.h"
#include "FakeClock.h"
#include "FakeSmartLock.h"
#include "Log.h"
#include "eQ3.h"

namespace {
const std::string TOPIC = "home/door";
const std::string LOCK_ADDRESS = "00:1a:22:aa:bb:cc";
const std::string USER_KEY = "00112233445566778899aabbccddeeff";

uint32_t nextRandom = 0;
uint32_t countingRandom() {
    return nextRandom++;
}

// A bridge on fake hardware, wired the way src/main.cpp wires the board.
struct BridgeOnFakeBoard {
    FakeClock clock;
    FakeSmartLock lock{LOCK_ADDRESS, USER_KEY};
    FakeWifi wifi;
    FakeMqtt mqtt{wifi};
    FakeBleRadio radio;
    FakeBoard board;
    eQ3 keyble{lock, clock, countingRandom, LOCK_ADDRESS, USER_KEY, 1};
    Bridge bridge{{TOPIC, ""}, wifi, mqtt, radio, board, clock, keyble};

    BridgeOnFakeBoard() {
        // While the Arduino loop sleeps, the lock worker task and the BLE stack keep going.
        clock.whileWaiting = [this] {
            keyble.poll();
            lock.deliverEvents();
        };
    }

    void runUntil(std::function<bool()> done, uint32_t maxMs = 200000) {
        uint32_t start = clock.millis();
        while (!done() && clock.millis() - start < maxMs) {
            bridge.loop();
            keyble.poll();
            lock.deliverEvents();
            clock.advance(10);
        }
    }

    bool published(const std::string &suffix, const std::string &message) {
        return mqtt.lastPublished(TOPIC + suffix) == message;
    }
};
} // namespace

void setUp() {
    Log::setSink([](const std::string &) {});
    nextRandom = 0;
}

void tearDown() {}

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

    // Then the command topic is reset first, so a reboot does not repeat it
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

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_boot_publishes_the_lock_state_battery_and_signal);
    RUN_TEST(test_boot_publishes_an_rssi_of_minus_100_untruncated);
    RUN_TEST(test_lock_command_locks_the_lock_and_publishes_locked);
    RUN_TEST(test_command_clears_the_command_topic_before_it_runs);
    RUN_TEST(test_wifi_is_off_while_the_bridge_talks_to_the_lock);
    RUN_TEST(test_after_a_command_ble_is_off_and_wifi_is_back_on);
    RUN_TEST(test_lock_out_of_range_is_published_as_timeout);
    RUN_TEST(test_boot_restarts_the_board_when_wifi_never_connects);
    return UNITY_END();
}
