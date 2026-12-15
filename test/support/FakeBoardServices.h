#ifndef TEST_SUPPORT_FAKE_BOARD_SERVICES_H
#define TEST_SUPPORT_FAKE_BOARD_SERVICES_H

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

// MQTT session over FakeWifi: it drops when WiFi goes away.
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

    // The broker connection is lost while WiFi stays up.
    void dropSession() { session = false; }

    bool connect() override {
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
            session = false;
        return session;
    }

    int state() override { return session ? 0 : failureState; }
    void subscribe(const std::string &topic) override { subscriptions.push_back(topic); }

    void publish(const std::string &topic, const std::string &message) override {
        if (connected())
            published.emplace_back(topic, message);
    }

    void loop() override {}

    std::string lastPublished(const std::string &topic) const {
        for (auto it = published.rbegin(); it != published.rend(); ++it)
            if (it->first == topic)
                return it->second;
        return "";
    }

private:
    FakeWifi &wifi;
    Clock &clock;
    bool session = false;
    int sessionWifiDrops = 0;
};

class FakeBleRadio : public BleRadio {
public:
    bool on = false;
    void powerOn() override { on = true; }
    void powerOff() override { on = false; }
};

// Mirrors the task watchdog: once armed, it records the longest time the board
// went without being fed.
class FakeBoard : public Board {
public:
    explicit FakeBoard(Clock &clock) : clock(clock) {}

    bool red = false;
    bool green = false;
    int watchdogFeeds = 0;
    std::string reasonForLastRestart = "power-on";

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
    std::string resetReason() override { return reasonForLastRestart; }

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

#endif // TEST_SUPPORT_FAKE_BOARD_SERVICES_H
