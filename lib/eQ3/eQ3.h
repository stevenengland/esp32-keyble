#ifndef DOOR_OPENER_EQ3_H
#define DOOR_OPENER_EQ3_H

#include <atomic>
#include <cstdint>
#include <ctime>
#include <functional>
#include <map>
#include <memory>
#include <queue>
#include <string>
#include <vector>
#include "BleTransport.h"
#include "Clock.h"
#include "Mutex.h"
#include "eQ3_constants.h"
#include "eQ3_message.h"

#define BLE_UUID_SERVICE "58e06900-15d8-11e6-b737-0002a5d5c51b"
#define BLE_UUID_WRITE "3141dd40-15db-11e6-a24b-0002a5d5c51b"
#define BLE_UUID_READ "359d4820-15db-11e6-82bd-0002a5d5c51b"
#define LOCK_TIMEOUT 35

// What the lock last reported, taken as one consistent set. status is a LockStatus, or
// LOCK_STATUS_AWAITING_ANSWER / LOCK_STATUS_TIMED_OUT while there is no answer.
struct LockReport {
    int status = UNKNOWN;
    int rssi = 0;
    bool rssiMeasured = false; // the lock was heard since markAwaitingAnswer()
    std::string rawData;       // the lock's status answer, empty until it comes; byte 1 holds the battery flag
};

class eQ3 : public BleTransportListener {
    std::map<ConnectionState,std::function<void(void)>> queue;

    void sendNextFragment();
    void sendPendingAcks();
    void releaseAnsweredFragment(char receivedType, const std::string &receivedData);
    void exchangeNonces();
    // Takes shared ownership: a message waiting for a connection state is held by the
    // queued step (std::function needs a copyable callable) and destroyed with it.
    bool sendMessage(std::shared_ptr<eQ3Message::Message> msg);
    void sendCommand(CommandType command);
    void sendPairingRequest(const std::string &cardkey);
    void resetConnection();
    void applyBleEvents();
    time_t nowSeconds();
    void startScan();

    std::queue<eQ3Message::MessageFragment> sendQueue;
    // Acks must not wait behind the unanswered request at the front of sendQueue.
    std::queue<eQ3Message::MessageFragment> ackQueue;
    std::vector<eQ3Message::MessageFragment> recvFragments;

    string address;

    BleTransport &transport;
    Clock &clock;
    std::function<uint32_t()> random;

    time_t lastActivity = 0;

    // What the BLE stack's task reports. The callbacks only set these; applyBleEvents()
    // (worker task, or whoever holds the mutex) acts on them.
    std::atomic<bool> scanning{false};  // a scan is running and the lock was not heard yet
    std::atomic<bool> lockSeen{false};
    std::atomic<int> lockRssi{0};
    std::atomic<bool> linkUp{false};
    std::atomic<bool> linkLost{false};
    // Set by endSession(). The next applyBleEvents() ends the session, also when endSession() itself had to
    // give up waiting for the mutex. Not every holder of the mutex calls it, so a write to the lock has to.
    std::atomic<bool> sessionOver{false};
    std::atomic<bool> scanEnded{false};
    std::atomic<int> otherDevicesInScan{0};

    // The last report. The worker task writes it and the loop task reads it, so it is
    // only touched with the mutex held.
    LockReport lastReport;

    Mutex mutex;
    std::function<void(LockStatus)> onStatusChange;
public:
    ClientState state;
    void lock();
    void unlock();
    void open();
    void pairingRequest(std::string cardkey);
    void connect();
    void disconnect();
    // Gives up the current session: stops using the BLE stack, forgets pending
    // steps and returns to DISCONNECTED, so the next command starts a fresh scan.
    // Call it when the command is over, whether the lock answered or not.
    void endSession();
    void updateInfo();
    void toggle();
    void setOnStatusChange(std::function<void(LockStatus)> cb);
    // A snapshot of the last report, safe to take from any task. When the worker holds the
    // mutex for longer than a moment (it is connecting), the snapshot says "awaiting an
    // answer": ask again later.
    LockReport report();
    // Call before sending a request: nothing from an earlier request must pass for its answer.
    void markAwaitingAnswer();
    // Gives up waiting for the answer and returns the outcome, taken in the same mutex hold:
    // an answer that arrived meanwhile is kept and returned instead of the timeout. If the
    // mutex cannot be had, the outcome is `inHand` (the caller's last snapshot) as timed out.
    LockReport markAnswerTimedOut(LockReport inHand);
    // Advances the connection state machine; the board calls it from a worker task.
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
