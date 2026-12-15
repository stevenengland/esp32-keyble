#ifndef DOOR_OPENER_EQ3_H
#define DOOR_OPENER_EQ3_H

#include <cstdint>
#include <atomic>
#include <deque>
#include <ctime>
#include <functional>
#include <map>
#include <memory>
#include <queue>
#include <string>
#include <vector>
#include "BleTransport.h"
#include "Clock.h"
#include "EventQueue.h"
#include "Mutex.h"
#include "Signal.h"
#include "eQ3_constants.h"
#include "eQ3_message.h"

#define BLE_UUID_SERVICE "58e06900-15d8-11e6-b737-0002a5d5c51b"
#define BLE_UUID_WRITE "3141dd40-15db-11e6-a24b-0002a5d5c51b"
#define BLE_UUID_READ "359d4820-15db-11e6-82bd-0002a5d5c51b"
#define LOCK_TIMEOUT 35

// Thread model: the lock worker task is the only one that changes the connection state.
// The BLE stack's task (the BleTransportListener callbacks) raises events and the Arduino
// loop task (commands, endSession) posts requests; poll() works both off, so neither
// touches the queues poll() is iterating. See eQ3.cpp, "hand-over".
class eQ3 : public BleTransportListener {
    std::map<ConnectionState,std::function<void(void)>> queue;

    void sendNextFragment();
    void sendPendingAcks();
    void exchangeNonces();
    // Takes shared ownership: a message waiting for a connection state is held by the
    // queued step (std::function needs a copyable callable) and destroyed with it.
    bool sendMessage(std::shared_ptr<eQ3Message::Message> msg);
    void sendCommand(CommandType command);
    void sendPairingRequest(const std::string &cardkey);
    void resetConnection();
    time_t nowSeconds();
    void connect();
    void startScan();

    // What the BLE stack's task reports; a plain record so it can cross tasks without allocating.
    struct BleEvent {
        enum Type { CONNECTED, DISCONNECTED, DEVICE_FOUND, SCAN_COMPLETE, NOTIFY } type;
        int value;       // DEVICE_FOUND: rssi, SCAN_COMPLETE: devices seen
        uint8_t length;  // NOTIFY: bytes in data
        char data[20];   // NOTIFY: one fragment (16 bytes) fits
    };
    static const size_t EVENT_QUEUE_CAPACITY = 32;

    // Hand work to the worker task; raise() never waits, post() is for the loop task.
    void raise(const BleEvent &event);
    void post(std::function<void()> work);
    void runPostedWork();
    void handle(const BleEvent &event);
    void handleConnected();
    void handleDisconnected();
    void handleDeviceFound(int rssi);
    void handleScanComplete(int devicesSeen);
    void handleNotify(const std::string &data);
    void handleEndSession();

    std::queue<eQ3Message::MessageFragment> sendQueue;
    // Acks must not wait behind the unanswered request at the front of sendQueue.
    std::queue<eQ3Message::MessageFragment> ackQueue;
    std::vector<eQ3Message::MessageFragment> recvFragments;

    string address;

    BleTransport &transport;
    Clock &clock;
    std::function<uint32_t()> random;

    time_t lastActivity = 0;

    bool scanEnded = false;
    int otherDevicesInScan = 0;

    EventQueue events{sizeof(BleEvent), EVENT_QUEUE_CAPACITY};
    Mutex inboxMutex;
    std::deque<std::function<void()>> inbox;
    std::atomic<bool> hasRequests{false};
    Signal sessionEnded;
    std::function<void(LockStatus)> onStatusChange;
public:
    ClientState state;
    int _LockStatus = 0;
    int _RSSI = 0;
    std::string raw_data;
    void lock();
    void unlock();
    void open();
    void pairingRequest(std::string cardkey);
    void disconnect();
    // Gives up the current session: stops using the BLE stack, forgets pending
    // steps and returns to DISCONNECTED, so the next command starts a fresh scan.
    // Call it when the command is over, whether the lock answered or not.
    // The worker does the work in its next poll(); on the board this waits (bounded)
    // until it has, so the caller can power the BLE stack down afterwards.
    void endSession();
    void updateInfo();
    void toggle();
    void setOnStatusChange(std::function<void(LockStatus)> cb);
    // Works off the events and requests handed over by other tasks and advances the
    // connection state machine; the board calls it from a worker task, in a loop.
    // Commands and BLE callbacks have no effect before the next poll().
    bool poll();

    void onDeviceFound(const std::string &address, int rssi) override;
    void onScanComplete(int devicesSeen) override;
    void onConnected() override;
    void onDisconnected() override;
    void onNotify(const std::string &data) override;

    eQ3(BleTransport &transport, Clock &clock, std::function<uint32_t()> random,
        std::string ble_address, std::string user_key, unsigned char user_id = 0xFF);
};

#endif //DOOR_OPENER_EQ3_H
