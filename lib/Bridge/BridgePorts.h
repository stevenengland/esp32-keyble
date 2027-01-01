#ifndef BRIDGE_PORTS_H
#define BRIDGE_PORTS_H

#include <string>

// The hardware and network services the Bridge drives. The board wires them
// to the Arduino WiFi, PubSubClient, BLE and GPIO APIs.

class WifiConnection {
public:
    virtual ~WifiConnection() = default;
    virtual void begin() = 0; // join the configured network
    virtual bool isConnected() = 0;
    virtual void setEnabled(bool enabled) = 0;
    virtual int rssi() = 0;
    virtual std::string ssid() = 0;
    virtual std::string localIp() = 0;
};

class MqttConnection {
public:
    virtual ~MqttConnection() = default;
    virtual bool connect() = 0;
    virtual bool connected() = 0;
    virtual int state() = 0; // PubSubClient connection state code
    // False when the connection did not take the request.
    virtual bool subscribe(const std::string &topic) = 0;
    virtual bool publish(const std::string &topic, const std::string &message) = 0;
    virtual void loop() = 0;
};

class BleRadio {
public:
    virtual ~BleRadio() = default;
    virtual void powerOn() = 0;
    virtual void powerOff() = 0;
    // True while a BLE connection is still established (or still closing).
    // The stack must not be powered off while it is: see Bridge::finishCommandWhenAnswered.
    virtual bool linkIsUp() = 0;
};

// Why the board last restarted.
struct ResetReason {
    std::string name;
    bool isFault; // a crash, a watchdog reset or a brownout
};

class Board {
public:
    virtual ~Board() = default;
    virtual void setLeds(bool red, bool green) = 0;
    virtual void restart() = 0; // does not return on the board
    virtual void feedWatchdog() = 0;
    virtual void yield() = 0;
    virtual ResetReason resetReason() = 0;
};

#endif // BRIDGE_PORTS_H
