#ifndef TEST_SUPPORT_BRIDGE_ON_FAKE_BOARD_H
#define TEST_SUPPORT_BRIDGE_ON_FAKE_BOARD_H

#include <functional>
#include <string>
#include <unity.h>
#include <vector>
#include "Bridge.h"
#include "BridgeSettings.h"
#include "FakeBoardServices.h"
#include "FakeClock.h"
#include "FakeSmartLock.h"
#include "eQ3.h"

inline const std::string TOPIC = "home/door";
inline const std::string LOCK_ADDRESS = "00:1a:22:aa:bb:cc";
inline const std::string USER_KEY = "00112233445566778899aabbccddeeff";

inline uint32_t nextRandom = 0;
inline uint32_t countingRandom() {
    return nextRandom++;
}

// A bridge on fake hardware, wired the way src/main.cpp wires the board.
struct BridgeOnFakeBoard {
    static constexpr uint32_t RUNAWAY_MS = 24 * 60 * 60 * 1000UL; // a bridge still waiting after a virtual day is stuck

    FakeClock clock;
    FakeSmartLock lock{LOCK_ADDRESS, USER_KEY, &clock};
    FakeWifi wifi;
    FakeMqtt mqtt{wifi, clock};
    FakeBleRadio radio{clock};
    FakeBoard board{clock};
    FakeLogDelivery logDelivery{clock};
    eQ3 keyble{lock, clock, countingRandom, LOCK_ADDRESS, USER_KEY, 1};
    Bridge bridge;
    std::function<void()> alsoWhileWaiting; // what a test adds to the other tasks
    uint32_t startedAt = 0;                 // for the check that the bridge does not wait forever

    explicit BridgeOnFakeBoard(const std::string &keyCard = "",
                               const std::vector<RetainedMessage> &announcements = {},
                               uint32_t statusCheckIntervalMin = STATUS_CHECK_INTERVAL_MIN)
        : bridge({TOPIC, keyCard, announcements, statusCheckIntervalMin}, wifi, mqtt, radio, board, clock, keyble,
                 logDelivery) {
        mqtt.onMessage = [this](const std::string &payload, bool kept) { bridge.onMqttMessage(payload, kept); };
        // While the Arduino loop sleeps, the lock worker task and the BLE stack keep going.
        clock.whileWaiting = [this] {
            if (clock.millis() - startedAt > RUNAWAY_MS)
                TEST_FAIL_MESSAGE("the bridge is still waiting after a virtual day");
            keyble.poll();
            lock.deliverEvents();
            if (alsoWhileWaiting)
                alsoWhileWaiting();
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

    // Every message published on a topic, oldest first.
    std::vector<std::string> publishedOn(const std::string &suffix) {
        std::vector<std::string> messages;
        for (const auto &entry : mqtt.published)
            if (entry.first == TOPIC + suffix)
                messages.push_back(entry.second);
        return messages;
    }

    bool published(const std::string &suffix, const std::string &message) {
        return mqtt.lastPublished(TOPIC + suffix) == message;
    }
};

#endif // TEST_SUPPORT_BRIDGE_ON_FAKE_BOARD_H
