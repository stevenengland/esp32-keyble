#ifndef BRIDGE_H
#define BRIDGE_H

#include <cstdint>
#include <deque>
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
// Every command received runs, in arrival order, in a BLE session of its own;
// its result is published before the next one starts.
class Bridge {
public:
    Bridge(BridgeConfig config, WifiConnection &wifi, MqttConnection &mqtt, BleRadio &bleRadio,
           Board &board, Clock &clock, eQ3 &keyble, LogDelivery &logDelivery);

    void begin();
    void loop();
    void onMqttMessage(const std::string &payload);

private:
    void pause(uint32_t ms);
    void restartBoard(const char *reason);
    void setupWifi();
    bool waitWhileWifiIsUp(uint32_t ms);
    bool setupMqtt();
    void setWifi(bool active);
    int wifiSignalQuality();
    bool publish(const std::string &topicSuffix, const std::string &message); // false when refused
    void publishState();
    void enqueueCommand(char command);
    void startNextCommand();
    void finishCommandWhenAnswered();
    bool commandMayWait();
    bool waitForLogServerAddress();
    void deliverLogWhenIdle();
    void deliverLogIfNoCommandWaits();
    bool waitForBleLinkToClose();
    void restartWhenBleStackIsUnusable();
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
    LogDelivery &logDelivery;

    // Commands received but not yet run, oldest first. Each runs in its own BLE session.
    std::deque<char> pendingCommands;
    bool wifiActive = false;
    bool statusUpdated = false;
    bool waitForAnswer = false;
    // WiFi was off for a lock session, so the next reconnect is expected.
    bool reconnectAfterSession = false;
    // The queued toggle's lock state was unknown, so a status session was run in front of it.
    bool toggleAskedForStatus = false;
    // A BLE link stayed open, so the BLE stack cannot be used again before the next boot.
    bool bleStackUnusable = false;
    uint32_t starttime = 0;
    uint32_t lastIdleDeliveryAt = 0;
    int status = 0;
    // What the lock reported when the last command finished; publishState publishes it.
    LockReport finishedReport;
};

#endif // BRIDGE_H
