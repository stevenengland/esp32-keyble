#ifndef TEST_SUPPORT_FAKE_SMART_LOCK_H
#define TEST_SUPPORT_FAKE_SMART_LOCK_H

#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>
#include "BleLinkLog.h"
#include "BleTransport.h"
#include "Clock.h"
#include "Log.h"
#include "eQ3_util.h"

// An eQ-3 Smart Lock on the other end of the radio. It speaks the keyble
// protocol: nonce exchange, authenticated status requests and commands. It
// only checks and builds frames with the crypto helpers, which test_crypto
// verifies against an independent reference implementation.
//
// Notifications and disconnects are queued like the BLE stack's own task would
// deliver them; deliverEvents() hands them to the listener. A message longer
// than one 16-byte fragment is sent fragment by fragment: like the real lock,
// it holds back the next fragment until the client acknowledged the last one.
// The lock does the same for what it receives: it acknowledges every fragment
// of a multi-fragment message but the last and reassembles the message.
// A scan ends after its duration of the given clock's time (without a clock it
// never ends).
class FakeSmartLock : public BleTransport {
public:
    static constexpr uint8_t STATUS_UNLOCKED = 2;
    static constexpr uint8_t STATUS_LOCKED = 3;
    static constexpr uint8_t STATUS_OPEN = 4;
    static constexpr uint8_t BATTERY_OK = 0x01;
    static constexpr uint8_t BATTERY_LOW = 0x81;
    // The status byte also carries other flags; the real lock reports 0x11 / 0x91 (bit 4 set).
    static constexpr uint8_t BATTERY_OK_WITH_FLAG = 0x11;
    static constexpr uint8_t BATTERY_LOW_WITH_FLAG = 0x91;

    FakeSmartLock(std::string address, const std::string &userKeyHex, Clock *clock = nullptr)
        : address(address), userKey(hexstring_to_string(userKeyHex)), clock(clock) {}

    // The types of the messages that the client sends and that a test counts.
    static constexpr uint8_t CONNECTION_REQUEST = 0x02;
    static constexpr uint8_t STATUS_REQUEST = 0x82;
    static constexpr uint8_t COMMAND = 0x87; // moves the lock

    // --- scenario knobs
    bool inRange = true;
    int rssi = -70;
    uint8_t lockStatus = STATUS_LOCKED;
    uint8_t battery = BATTERY_OK;
    bool corruptReplyAuth = false;
    int writesToLose = 0; // the next N writes are recorded but never reach the lock
    // A status reply carries 8 payload bytes in one fragment; every extra
    // fragment adds 15 more, as the protocol pads secure payloads to 8 + 15n.
    int statusReplyFragments = 1;
    // The lock advertises but refuses the connection (e.g. it is busy with another client).
    bool acceptsConnections = true;
    std::vector<std::string> otherDevices; // other advertisers heard on every scan
    bool channelOpens = true; // false: service/characteristic discovery fails
    bool scanStarts = true; // false: the stack refuses the scan, which the board transport logs
    bool repeatSecurityCounter = false; // the lock's answers do not count up
    // The lock never sends the STATUS_INFO answer to the next N status requests.
    int statusInfoAnswersToLose = 0;

    // --- what the client did
    std::vector<std::string> received;
    std::vector<std::string> sent; // every fragment handed to the client
    std::vector<std::string> fragmentAcks;
    // Complete messages the client sent (type byte first), reassembled from their fragments.
    // The padding of the last fragment is kept.
    std::vector<std::string> receivedMessages;
    int scans = 0;
    int connectAttempts = 0;
    int channelAttempts = 0;
    bool isConnected() const { return connected; }
    bool isScanning() const { return scanning; }

    // How many of the received messages have this type.
    int countMessages(uint8_t type) const {
        int messages = 0;
        for (const std::string &message : receivedMessages)
            if (static_cast<uint8_t>(message[0]) == type)
                messages++;
        return messages;
    }

    // The lock tells the client on its own that its state changed (e.g. someone turned the key).
    void announceStatusChange() { replyPlain(STATUS_CHANGED, ""); }

    void deliverEvents() {
        if (scanning && clock && clock->millis() >= scanEndsAt) {
            scanning = false;
            int devicesSeen = (int) otherDevices.size() + (inRange ? 1 : 0);
            later([this, devicesSeen] { listener->onScanComplete(devicesSeen); });
        }
        while (!pending.empty()) {
            auto event = pending.front();
            pending.pop_front();
            event();
        }
    }

    // --- BleTransport
    void setListener(BleTransportListener *newListener) override { listener = newListener; }

    void startScan(uint32_t durationSeconds) override {
        scans++;
        if (!scanStarts) {
            Log::error("BLE", "scan_start_failed");
            return;
        }
        scanning = true;
        scanEndsAt = (clock ? clock->millis() : 0) + durationSeconds * 1000;
        for (const std::string &other : otherDevices)
            later([this, other] { listener->onDeviceFound(other, -80); });
        if (inRange)
            later([this] { listener->onDeviceFound(address, rssi); });
    }

    void stopScan() override { scanning = false; }

    bool connect(const std::string &target) override {
        connectAttempts++;
        if (!inRange || !acceptsConnections || target != address)
            return false;
        connected = true;
        listener->onConnected();
        return true;
    }

    bool openLockChannel() override {
        channelAttempts++;
        return channelOpens;
    }

    void write(const std::string &fragment) override {
        received.push_back(fragment);
        if (writesToLose > 0) {
            writesToLose--;
            return;
        }
        respondTo(fragment);
    }

    void disconnect() override { dropLink(false); }

    void closeAtSessionEnd() override { dropLink(true); }

private:
    static constexpr int HCI_LOCAL_HOST_TERMINATED_REASON = 0x216; // as NimBLE numbers it
    static constexpr uint8_t FRAGMENT_ACK = 0x00;
    static constexpr uint8_t CONNECTION_INFO = 0x03;
    static constexpr uint8_t PAIRING_REQUEST = 0x04;
    static constexpr uint8_t STATUS_CHANGED = 0x05;
    static constexpr uint8_t ANSWER_WITH_SECURITY = 0x81;
    static constexpr uint8_t STATUS_INFO = 0x83;

    void dropLink(bool atSessionEnd) {
        if (!connected)
            return;
        connected = false;
        // As the board's transport does when the stack reports the end of the link.
        logLinkDown(HCI_LOCAL_HOST_TERMINATED_REASON, atSessionEnd);
        later([this] { listener->onDisconnected(); });
    }

    void later(std::function<void()> event) { pending.push_back(event); }

    void notify(const std::string &message) {
        const size_t payloadSize = 15;
        size_t fragments = (message.size() + payloadSize - 1) / payloadSize;
        for (size_t i = 0; i < fragments; i++) {
            std::string fragment(1, (char) ((i ? 0x00 : 0x80) + (fragments - 1 - i)));
            fragment += message.substr(i * payloadSize, payloadSize);
            fragment.resize(16, '\0');
            outbox.push_back(fragment);
        }
        releaseFragments();
    }

    // Hands fragments to the radio until one needs an acknowledgement.
    void releaseFragments() {
        while (!awaitedAck && !outbox.empty()) {
            std::string fragment = outbox.front();
            outbox.pop_front();
            bool lastOfMessage = (fragment[0] & 0x7F) == 0;
            if (!lastOfMessage)
                awaitedAck = (uint8_t) fragment[0];
            sent.push_back(fragment);
            later([this, fragment] { listener->onNotify(fragment); });
        }
    }

    void acknowledge(const std::string &ackFrame) {
        fragmentAcks.push_back(ackFrame);
        if (awaitedAck && (uint8_t) ackFrame[2] == awaitedAck) {
            awaitedAck = 0;
            releaseFragments();
        }
    }

    void respondTo(const std::string &fragment) {
        bool singleFragment = (uint8_t) fragment[0] == 0x80;
        if (singleFragment && fragment[1] == FRAGMENT_ACK) {
            acknowledge(fragment);
            return;
        }
        bool firstFragment = (fragment[0] & 0x80) != 0;
        if (firstFragment)
            incoming.clear();
        incoming += fragment.substr(1);
        bool lastFragment = (fragment[0] & 0x7F) == 0;
        if (!lastFragment) {
            replyPlain(FRAGMENT_ACK, std::string(1, fragment[0]));
            return;
        }
        std::string message;
        message.swap(incoming);
        receivedMessages.push_back(message);
        respondToMessage(message);
    }

    void respondToMessage(const std::string &message) {
        uint8_t type = message[0];
        if (type == CONNECTION_REQUEST) {
            clientNonce = message.substr(2, 8);
            replyPlain(CONNECTION_INFO, std::string(1, message[1]) + lockNonce + std::string("\x00\x01\x02", 3));
            return;
        }
        if (type == PAIRING_REQUEST) {
            replySecure(ANSWER_WITH_SECURITY, std::string(8, '\0'));
            return;
        }
        std::string plain;
        if (!openSecure(message, plain))
            return;
        if (type == STATUS_REQUEST) {
            if (statusInfoAnswersToLose > 0)
                statusInfoAnswersToLose--;
            else
                replySecure(STATUS_INFO, statusPayload());
        } else if (type == COMMAND) {
            static const uint8_t statusAfterCommand[] = {STATUS_LOCKED, STATUS_UNLOCKED, STATUS_OPEN};
            lockStatus = statusAfterCommand[(uint8_t) plain[0]];
            replySecure(ANSWER_WITH_SECURITY, std::string(8, '\0'));
            replyPlain(STATUS_CHANGED, "");
        }
    }

    // Decrypts a client message and checks its authentication value.
    bool openSecure(const std::string &message, std::string &plain) {
        char type = message[0];
        std::string encrypted = message.substr(1, 8);
        uint16_t counter = ((uint8_t) message[9] << 8) | (uint8_t) message[10];
        std::string auth = message.substr(11, 4);
        plain = crypt_data(encrypted, type, lockNonce, counter, userKey);
        return compute_auth_value(plain, type, lockNonce, counter, userKey) == auth;
    }

    void replyPlain(uint8_t type, const std::string &data) {
        notify(std::string(1, (char) type) + data);
    }

    void replySecure(uint8_t type, std::string data) {
        if (!repeatSecurityCounter)
            lockCounter++;
        std::string auth = compute_auth_value(data, type, clientNonce, lockCounter, userKey);
        if (corruptReplyAuth)
            auth[0] ^= 0xFF;
        std::string message(1, (char) type);
        message += crypt_data(data, type, clientNonce, lockCounter, userKey);
        message += (char) (lockCounter >> 8);
        message += (char) lockCounter;
        message += auth;
        notify(message);
    }

    std::string statusPayload() {
        std::string payload(8 + 15 * (statusReplyFragments - 1), '\0');
        payload[1] = (char) battery;
        payload[2] = (char) lockStatus;
        return payload;
    }

    std::string address;
    std::string userKey;
    Clock *clock;
    BleTransportListener *listener = nullptr;
    bool scanning = false;
    uint32_t scanEndsAt = 0;
    bool connected = false;
    std::deque<std::function<void()>> pending;
    std::deque<std::string> outbox;
    std::string incoming; // payload of the fragments of the client's message received so far
    uint8_t awaitedAck = 0; // status byte of the fragment the lock waits to see acknowledged
    std::string lockNonce = std::string("\xA0\xA1\xA2\xA3\xA4\xA5\xA6\xA7", 8);
    std::string clientNonce;
    uint16_t lockCounter = 0;
};

#endif // TEST_SUPPORT_FAKE_SMART_LOCK_H
