#ifndef TEST_SUPPORT_SESSION_START_H
#define TEST_SUPPORT_SESSION_START_H

#include <cstdint>
#include <functional>
#include <string>
#include <unity.h>
#include "BridgeOnFakeBoard.h"
#include "LogCapture.h"

inline const uint32_t SECOND_MS = 1000;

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

// Boots with the lock out of range, so the bridge ends up knowing nothing about the lock ("timeout").
inline void bootWithUnknownLockState(BridgeOnFakeBoard &board) {
    board.lock.inRange = false;
    board.bridge.begin();
    board.runUntil([&] { return board.published("/state", "timeout"); });
    board.mqtt.published.clear();
    board.lock.inRange = true;
}

inline const uint8_t CONNECTION_REQUEST = 0x02; // the type of a message to the lock
inline const uint8_t STATUS_REQUEST = 0x82;
inline const uint8_t MOVEMENT = 0x87;

// How many messages of this type the lock has received.
inline int messagesTo(const FakeSmartLock &lock, uint8_t type) {
    int messages = 0;
    for (const std::string &message : lock.receivedMessages)
        if (static_cast<uint8_t>(message[0]) == type)
            messages++;
    return messages;
}

#endif // TEST_SUPPORT_SESSION_START_H
