#ifndef TEST_SUPPORT_FAKE_BOARD_SERVICES_H
#define TEST_SUPPORT_FAKE_BOARD_SERVICES_H

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>
#include "BridgePorts.h"
#include "Clock.h"

// Thrown by FakeBoard::restart(): on the board, restart() never returns.
struct BoardRestarted {};

class FakeWifi : public WifiConnection {
public:
    // How many status checks after begin() until the network is joined; -1 = never.
    int checksUntilConnected = 0;
    bool enabled = true;
    int drops = 0; // times an established connection went away

    void begin() override {
        joining = true;
        checks = 0;
    }

    bool isConnected() override {
        if (connected || !joining || !enabled)
            return connected;
        if (checksUntilConnected >= 0 && checks++ >= checksUntilConnected)
            connected = true;
        return connected;
    }

    void setEnabled(bool on) override {
        enabled = on;
        if (!on) {
            if (connected)
                drops++;
            connected = false;
            joining = false;
        }
    }

    // The network goes away on its own; the radio stays enabled.
    void dropConnection() {
        if (connected)
            drops++;
        connected = false;
        joining = false;
    }

    int rssi() override { return -60; }
    std::string ssid() override { return "test-network"; }
    std::string localIp() override { return "192.168.0.50"; }

private:
    bool joining = false;
    bool connected = false;
    int checks = 0;
};

// MQTT session over FakeWifi: it drops when WiFi goes away. What was not read by then is lost, as with
// a clean session and QoS 0. The broker sends the bridge its own messages on the command topic back.
class FakeMqtt : public MqttConnection {
public:
    FakeMqtt(FakeWifi &wifi, Clock &clock) : wifi(wifi), clock(clock) {}

    std::vector<std::pair<std::string, std::string>> published;
    std::vector<std::string> subscriptions;

    int connectFailures = 0; // connect() attempts that fail before one may succeed
    int connectAttempts = 0;
    std::vector<uint32_t> attemptTimes; // clock reading of every connect() attempt
    int failureState = -2; // PubSubClient state code reported after a failed connect
    int dropWifiAfterAttempts = -1; // WiFi goes away once this many attempts were made; -1 = never
    bool refusesPublish = false;
    bool refusesSubscribe = false;
    TlsError tlsError{0, ""};
    int lastWillsPublished = 0;

    // A message as it reaches the bridge.
    struct Message {
        std::string payload;
        bool retainFlag;
        Message(const std::string &payload, bool retainFlag = false) : payload(payload), retainFlag(retainFlag) {}
        Message(const char *payload) : Message(std::string(payload)) {}
    };
    std::deque<Message> incoming; // messages on the command topic that were not read yet
    int unreadAcknowledgements = 0; // the broker answers every subscription before it sends messages
    std::function<void(const std::string &, bool retainFlag)> onMessage;
    std::string retained; // what the broker keeps for the command topic and sends after every subscription
    bool refusesClear = false;
    bool losesClear = false; // the connection takes it, but it never reaches the broker

    // Another client sends a command. Without a session the broker has nobody to pass it on to. The
    // broker sets the retain flag only on what it sends because of a new subscription, not on what it
    // passes on to an existing one (MQTT 3.1.1, 3.3.1.3).
    void receive(const std::string &message, bool retain = false) {
        if (retain)
            retained = message;
        if (connected())
            incoming.push_back(message);
    }

    // The broker connection is lost while WiFi stays up.
    void dropSession() {
        if (!session)
            return;
        endSession();
        keptMessages[lastWill.topic] = lastWill.message;
        lastWillsPublished++;
    }

    // What the broker keeps for a topic other than the command topic (see retained).
    std::string kept(const std::string &topic) {
        connected(); // notices a session that is gone
        return keptMessages[topic];
    }

    // Sets what the broker keeps for such a topic, as another client or a restart of the broker would.
    void keep(const std::string &topic, const std::string &message) { keptMessages[topic] = message; }

    bool connect(const LastWill &will) override {
        connected(); // notices a session that is gone
        lastWill = will;
        connectAttempts++;
        attemptTimes.push_back(clock.millis());
        if (connectAttempts == dropWifiAfterAttempts)
            wifi.dropConnection();
        if (connectFailures > 0) {
            connectFailures--;
            return false;
        }
        session = wifi.isConnected();
        sessionWifiDrops = wifi.drops;
        return session;
    }

    bool connected() override {
        if (!wifi.isConnected() || wifi.drops != sessionWifiDrops)
            dropSession();
        return session;
    }

    void disconnect() override {
        if (connected())
            endSession();
    }

    int state() override { return session ? 0 : failureState; }
    TlsError lastTlsError() override { return tlsError; }
    bool subscribe(const std::string &topic) override {
        subscriptions.push_back(topic);
        if (refusesSubscribe)
            return false;
        unreadAcknowledgements++;
        subscribedTopic = topic;
        if (!retained.empty())
            incoming.push_back({retained, true});
        return true;
    }

    bool publish(const std::string &topic, const std::string &message) override {
        if (!connected() || refusesPublish)
            return false;
        published.emplace_back(topic, message);
        // Sent without the retain flag, as on the board: what the broker keeps stays as it is.
        if (topic == subscribedTopic)
            incoming.push_back(message);
        return true;
    }

    bool publishRetained(const std::string &topic, const std::string &message) override {
        if (!publish(topic, message))
            return false;
        if (topic == subscribedTopic)
            retained = message;
        else
            keptMessages[topic] = message;
        return true;
    }

    bool clearRetained(const std::string &topic) override {
        if (!connected() || refusesClear)
            return false;
        if (losesClear)
            return true;
        retained.clear();
        if (topic == subscribedTopic)
            incoming.push_back("");
        return true;
    }

    bool hasUnreadData() override { return connected() && (unreadAcknowledgements > 0 || !incoming.empty()); }

    // One packet per call, as the MQTT library reads them.
    void loop() override {
        if (!hasUnreadData())
            return;
        if (unreadAcknowledgements > 0) {
            unreadAcknowledgements--;
            return;
        }
        const Message message = incoming.front();
        incoming.pop_front();
        onMessage(message.payload, message.retainFlag);
    }

    std::string lastPublished(const std::string &topic) const {
        for (auto it = published.rbegin(); it != published.rend(); ++it)
            if (it->first == topic)
                return it->second;
        return "";
    }

private:
    void endSession() {
        session = false;
        subscribedTopic.clear();
        incoming.clear();
        unreadAcknowledgements = 0;
    }

    FakeWifi &wifi;
    Clock &clock;
    LastWill lastWill;
    std::map<std::string, std::string> keptMessages; // by topic
    bool session = false;
    std::string subscribedTopic;
    int sessionWifiDrops = 0;
};

class FakeBleRadio : public BleRadio {
public:
    explicit FakeBleRadio(Clock &clock) : clock(clock) {}

    bool on = false;
    uint32_t powerOnMs = 0; // how long the radio takes to start
    int linkChecksUntilClosed = 0; // how many checks report the link up; -1 = it never closes
    int linkChecks = 0;
    uint32_t firstLinkCheckAt = 0; // clock reading of the first and the last check of this session
    uint32_t lastLinkCheckAt = 0;
    int powerOffsWhileLinkUp = 0;
    uint32_t poweredOffAt = 0;

    void powerOn() override {
        if (powerOnMs > 0)
            clock.delay(powerOnMs);
        on = true;
        linkChecks = 0;
    }

    void powerOff() override {
        if (linkIsUpNow())
            powerOffsWhileLinkUp++;
        on = false;
        poweredOffAt = clock.millis();
    }

    bool linkIsUp() override {
        if (linkChecks == 0)
            firstLinkCheckAt = clock.millis();
        lastLinkCheckAt = clock.millis();
        bool up = linkIsUpNow();
        linkChecks++;
        return up;
    }

private:
    bool linkIsUpNow() const { return linkChecksUntilClosed < 0 || linkChecks < linkChecksUntilClosed; }

    Clock &clock;
};

// Mirrors the task watchdog: once armed, it records the longest time the board
// went without being fed.
class FakeBoard : public Board {
public:
    explicit FakeBoard(Clock &clock) : clock(clock) {}

    bool red = false;
    bool green = false;
    int watchdogFeeds = 0;
    ResetReason lastReset{"power_on", false};

    void setLeds(bool redOn, bool greenOn) override {
        red = redOn;
        green = greenOn;
    }

    void restart() override { throw BoardRestarted(); }

    void feedWatchdog() override {
        watchdogFeeds++;
        longestGap = longestUnfedMs();
        lastFeed = clock.millis();
    }

    void yield() override {}
    ResetReason resetReason() override { return lastReset; }

    uint32_t unfedMs() { return clock.millis() - lastFeed; }

    void armWatchdog() {
        lastFeed = clock.millis();
        longestGap = 0;
    }

    // Longest unfed stretch since the watchdog was armed, up to now.
    uint32_t longestUnfedMs() {
        uint32_t current = clock.millis() - lastFeed;
        return current > longestGap ? current : longestGap;
    }

private:
    Clock &clock;
    uint32_t lastFeed = 0;
    uint32_t longestGap = 0;
};

// A log server as Bridge sees it.
class FakeLogDelivery : public LogDelivery {
public:
    explicit FakeLogDelivery(Clock &clock) : clock(clock) {}

    uint32_t addressKnownAt = 0; // clock reading from which on no lookup is pending
    uint32_t attemptMs = 0;      // how long one delivery takes
    std::vector<uint32_t> attemptTimes;
    std::function<void()> onNetworkJoined;
    std::function<void()> onDeliver;

    void networkJoined() override {
        if (onNetworkJoined)
            onNetworkJoined();
    }

    bool waitsForAddress() override { return clock.millis() < addressKnownAt; }

    void deliver() override {
        attemptTimes.push_back(clock.millis());
        if (onDeliver)
            onDeliver();
        if (attemptMs > 0)
            clock.delay(attemptMs);
    }

private:
    Clock &clock;
};

#endif // TEST_SUPPORT_FAKE_BOARD_SERVICES_H
