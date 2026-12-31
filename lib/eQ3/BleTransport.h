#ifndef DOOR_OPENER_BLE_TRANSPORT_H
#define DOOR_OPENER_BLE_TRANSPORT_H

#include <cstdint>
#include <string>

// Events a BleTransport reports back. Calls may arrive on the BLE stack's task.
class BleTransportListener {
public:
    virtual ~BleTransportListener() = default;
    virtual void onDeviceFound(const std::string &address, int rssi) = 0;
    // A scan ran to its end (duration over). devicesSeen counts the distinct
    // devices heard during it. Not required after stopScan().
    virtual void onScanComplete(int devicesSeen) = 0;
    virtual void onConnected() = 0;
    virtual void onDisconnected() = 0;
    virtual void onNotify(const std::string &data) = 0;
};

// What eQ3 needs from a BLE stack to talk to one Smart Lock.
class BleTransport {
public:
    virtual ~BleTransport() = default;
    virtual void setListener(BleTransportListener *listener) = 0;
    // Non-blocking; every advertisement seen is reported via onDeviceFound.
    virtual void startScan(uint32_t durationSeconds) = 0;
    virtual void stopScan() = 0;
    // Blocking. Reports onConnected before returning when the link is up.
    virtual bool connect(const std::string &address) = 0;
    // Discovers the lock's service and subscribes to its notifications.
    // Returns false when the lock does not offer the expected service or
    // characteristics; the link is then unusable and the caller should drop it.
    virtual bool openLockChannel() = 0;
    // Writes one 16-byte message fragment.
    virtual void write(const std::string &fragment) = 0;
    // Gives up a link that cannot be used.
    virtual void disconnect() = 0;
    // Drops the link because the session is over, the only close that is expected.
    virtual void closeAtSessionEnd() = 0;
};

#endif // DOOR_OPENER_BLE_TRANSPORT_H
