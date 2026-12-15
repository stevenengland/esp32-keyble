#ifndef BRIDGE_H
#define BRIDGE_H

#include <cstdint>
#include <string>
#include "BridgePorts.h"
#include "Clock.h"
#include "eQ3.h"

struct BridgeConfig {
    std::string mqttTopic;
    std::string keyBleKeyCode;
};

// MQTT <-> Smart Lock bridge: takes commands from MQTT, switches WiFi off while
// it talks to the lock over BLE, then reconnects and publishes the result.
class Bridge {
public:
    Bridge(BridgeConfig config, WifiConnection &wifi, MqttConnection &mqtt, BleRadio &bleRadio,
           Board &board, Clock &clock, eQ3 &keyble);

    void begin();
    void loop();
    void onMqttMessage(const std::string &payload);

private:
    void pause(uint32_t ms);
    void setupWifi();
    void setupMqtt();
    void setWifi(bool active);
    int wifiSignalQuality();
    void publish(const std::string &topicSuffix, const std::string &message);
    void publishState();
    void startPendingCommand();
    void finishCommandWhenAnswered();
    void allLedsOff();
    void redLedOn(int duration);
    void greenLedOn(int duration);

    BridgeConfig config;
    WifiConnection &wifi;
    MqttConnection &mqtt;
    BleRadio &bleRadio;
    Board &board;
    Clock &clock;
    eQ3 &keyble;

    bool do_open = false;
    bool do_lock = false;
    bool do_unlock = false;
    bool do_status = false;
    bool do_toggle = false;
    bool do_pair = false;
    bool wifiActive = false;
    bool statusUpdated = false;
    bool waitForAnswer = false;
    uint32_t starttime = 0;
    int status = 0;
};

#endif // BRIDGE_H
