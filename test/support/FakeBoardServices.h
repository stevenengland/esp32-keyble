#ifndef TEST_SUPPORT_FAKE_BOARD_SERVICES_H
#define TEST_SUPPORT_FAKE_BOARD_SERVICES_H

#include <string>
#include <utility>
#include <vector>
#include "BridgePorts.h"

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
    explicit FakeMqtt(FakeWifi &wifi) : wifi(wifi) {}

    std::vector<std::pair<std::string, std::string>> published;
    std::vector<std::string> subscriptions;

    bool connect() override {
        session = wifi.isConnected();
        sessionWifiDrops = wifi.drops;
        return session;
    }

    bool connected() override {
        if (!wifi.isConnected() || wifi.drops != sessionWifiDrops)
            session = false;
        return session;
    }

    int state() override { return session ? 0 : -2; }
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
    bool session = false;
    int sessionWifiDrops = 0;
};

class FakeBleRadio : public BleRadio {
public:
    bool on = false;
    void powerOn() override { on = true; }
    void powerOff() override { on = false; }
};

class FakeBoard : public Board {
public:
    bool red = false;
    bool green = false;
    int watchdogFeeds = 0;

    void setLeds(bool redOn, bool greenOn) override {
        red = redOn;
        green = greenOn;
    }

    void restart() override { throw BoardRestarted(); }
    void feedWatchdog() override { watchdogFeeds++; }
    void yield() override {}
};

#endif // TEST_SUPPORT_FAKE_BOARD_SERVICES_H
