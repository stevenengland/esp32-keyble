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

// What the TLS library kept. Code 0: nothing. It belongs to the last connect() only when state() is
// then -2 (network or TLS failure) and the code is negative and not -1; otherwise it can be left from
// an earlier connection or mean nothing, and must not be logged.
struct TlsError {
    int code;
    std::string text;
};

// What the broker publishes, retained, when the connection breaks without a disconnect().
struct LastWill {
    std::string topic;
    std::string message;
};

// A message that the broker keeps for everybody who subscribes later. An empty one clears the topic.
struct RetainedMessage {
    std::string topic;
    std::string message;
};

class MqttConnection {
public:
    virtual ~MqttConnection() = default;
    virtual bool connect(const LastWill &will) = 0;
    // Says goodbye, so that the broker does not publish the last will. Returns when the goodbye has had
    // time to leave the board. Does nothing without a connection.
    virtual void disconnect() = 0;
    virtual bool connected() = 0;
    virtual int state() = 0; // PubSubClient connection state code
    virtual TlsError lastTlsError() = 0;
    // False when the connection did not take the request.
    virtual bool subscribe(const std::string &topic) = 0;
    virtual bool publish(const std::string &topic, const std::string &message) = 0;
    // The broker keeps it. May enlarge the connection's buffer, so never call it while a message is
    // delivered from there (Bridge::onMqttMessage).
    virtual bool publishRetained(const std::string &topic, const std::string &message) = 0;
    virtual bool clearRetained(const std::string &topic) = 0; // the broker forgets the message it keeps
    virtual bool hasUnreadData() = 0; // true while loop() still has something to read
    virtual void loop() = 0;          // reads at most one packet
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

// Takes waiting log lines to a server. Bridge only picks the moment; no call fails.
class LogDelivery {
public:
    virtual ~LogDelivery() = default;
    virtual void networkJoined() = 0;   // a server given by name can be looked up now
    virtual bool waitsForAddress() = 0; // true while that lookup has no answer yet; never blocks
    virtual void deliver() = 0;         // at most one attempt, which blocks for up to 2 seconds
};

// For a bridge without a log server.
class NoLogDelivery : public LogDelivery {
public:
    void networkJoined() override {}
    bool waitsForAddress() override { return false; }
    void deliver() override {}
};

#endif // BRIDGE_PORTS_H
