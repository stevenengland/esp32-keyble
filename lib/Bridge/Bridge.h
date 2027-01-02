#ifndef BRIDGE_H
#define BRIDGE_H

#include <cstdint>
#include <deque>
#include <string>
#include <vector>
#include "BridgePorts.h"
#include "Clock.h"
#include "eQ3.h"

struct BridgeConfig {
    std::string mqttTopic;
    std::string keyBleKeyCode;
    std::vector<RetainedMessage> announcements; // published after every connect to the broker
    uint32_t statusCheckIntervalMin;            // from the last session to the next check; 0: no checks, no retries
};

// MQTT <-> Smart Lock bridge: takes commands from MQTT, switches WiFi off while
// it talks to the lock over BLE, then reconnects and publishes the result.
// The commands received run in arrival order, each in a BLE session of its own;
// its result is published before the next one starts. The door never moves because
// of an old command: see onMqttMessage and dropNextCommandWhenTooOld.
class Bridge {
public:
    Bridge(BridgeConfig config, WifiConnection &wifi, MqttConnection &mqtt, BleRadio &bleRadio,
           Board &board, Clock &clock, eQ3 &keyble, LogDelivery &logDelivery);

    void begin();
    void loop();
    // kept: the broker had stored the message and sent it because of the subscription.
    void onMqttMessage(const std::string &payload, bool kept = false);

private:
    void pause(uint32_t ms);
    void restartBoard(const char *reason);
    void setupWifi();
    bool waitWhileWifiIsUp(uint32_t ms);
    bool setupMqtt();
    void publishAnnouncements();
    void setWifi(bool active);
    int wifiSignalQuality();
    bool publish(const std::string &topicSuffix, const std::string &message); // false when refused
    bool publishRetained(const std::string &topicSuffix, const std::string &message); // the broker keeps it
    bool reportPublish(const std::string &topic, const std::string &message, bool accepted);
    void publishProgress(char command);
    void publishState();
    void ignoreKeptCommand(const char *name);
    void enqueueCommand(char command);
    bool dropNextCommandWhenTooOld();
    bool statusCheckIsDue();
    void startNextSession();
    void finishCommandWhenAnswered();
    void readArrivedCommands();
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

    struct PendingCommand {
        char command;
        uint32_t receivedAt; // or last repeated
    };
    void logDropped(const PendingCommand &dropped, const char *reason);

    // Commands received but not yet run, oldest first. Each runs in its own BLE session.
    std::deque<PendingCommand> pendingCommands;
    bool wifiActive = false;
    // A session's result is not out yet. No next command and no planned restart until it is.
    bool statusUpdated = false;
    // A session had WiFi off and the result is not sent yet. A lost connection is no warning then.
    bool reconnectExpected = false;
    bool waitForAnswer = false;
    // The queued toggle's lock state was unknown, so a status session was run in front of it.
    bool toggleAskedForStatus = false;
    // A BLE link stayed open, so the BLE stack cannot be used again before the next boot.
    bool bleStackUnusable = false;
    uint32_t starttime = 0;
    uint32_t lastSessionEndedAt = 0;
    // Status requests that still follow the last session, because it gave no clear answer.
    int statusRetriesLeft = 0;
    uint32_t lastIdleDeliveryAt = 0;
    int status = 0;
    // What the lock reported when the last command finished; publishState publishes it.
    LockReport finishedReport;
};

#endif // BRIDGE_H
