#ifndef TEST_SUPPORT_NIMBLE_DEVICE_H
#define TEST_SUPPORT_NIMBLE_DEVICE_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

// The part of NimBLE-Arduino 1.4.3 that lib/Esp32Ble uses, with one lock that has the expected
// service. On the board a waiting library call lets the NimBLE host task run; here the hook
// whenDescriptorIsFound stands for what that task does before the caller goes on.

const uint8_t BLE_ADDR_PUBLIC = 0;
const int BLE_GAP_EVENT_DISCONNECT = 1;
struct ble_gap_event {
    int type;
    struct {
        int reason;
    } disconnect;
};
struct ble_gap_event_listener {};
using ble_gap_event_fn = int (*)(ble_gap_event *, void *);
inline int ble_gap_event_listener_register(ble_gap_event_listener *, ble_gap_event_fn, void *) { return 0; }

class NimBLEUUID {
public:
    explicit NimBLEUUID(const std::string &) {}
    explicit NimBLEUUID(uint16_t) {}
};

class NimBLEAddress {
public:
    NimBLEAddress(const std::string &text, uint8_t) : text(text) {}
    std::string toString() const { return text; }

private:
    std::string text;
};

class NimBLEAdvertisedDevice {
public:
    NimBLEAddress getAddress() { return NimBLEAddress("", BLE_ADDR_PUBLIC); }
    int getRSSI() { return 0; }
};

class NimBLEAdvertisedDeviceCallbacks {
public:
    virtual ~NimBLEAdvertisedDeviceCallbacks() = default;
    virtual void onResult(NimBLEAdvertisedDevice *device) = 0;
};

class NimBLEScanResults {
public:
    int getCount() { return 0; }
};

class NimBLEScan {
public:
    void setAdvertisedDeviceCallbacks(NimBLEAdvertisedDeviceCallbacks *) {}
    void setActiveScan(bool) {}
    void setInterval(uint16_t) {}
    void setWindow(uint16_t) {}
    bool start(uint32_t, void (*)(NimBLEScanResults), bool) { return true; }
    bool stop() { return true; }
};

class NimBLEClient;

class NimBLEClientCallbacks {
public:
    virtual ~NimBLEClientCallbacks() = default;
    virtual void onConnect(NimBLEClient *client) = 0;
    virtual void onDisconnect(NimBLEClient *client) = 0;
};

class NimBLERemoteDescriptor {};

class NimBLERemoteCharacteristic {
public:
    using notify_callback = std::function<void(NimBLERemoteCharacteristic *, uint8_t *, size_t, bool)>;

    explicit NimBLERemoteCharacteristic(NimBLEClient &client) : client(client) {}

    int writes = 0;
    bool subscribed = false;

    NimBLERemoteDescriptor *getDescriptor(const NimBLEUUID &uuid);
    bool subscribe(bool notifications, notify_callback callback);
    bool writeValue(const uint8_t *data, size_t length, bool response);

private:
    NimBLEClient &client;
    NimBLERemoteDescriptor descriptor;
};

class NimBLERemoteService {
public:
    explicit NimBLERemoteService(NimBLEClient &client) : characteristic(client) {}
    NimBLERemoteCharacteristic *getCharacteristic(const NimBLEUUID &) { return &characteristic; }

    NimBLERemoteCharacteristic characteristic; // the lock has two, but one will do here
};

class NimBLEClient {
public:
    std::function<void()> whenDescriptorIsFound;
    std::function<void()> whenSubscribed;
    NimBLERemoteService service{*this};

    void setClientCallbacks(NimBLEClientCallbacks *newCallbacks, bool) { callbacks = newCallbacks; }
    void setConnectTimeout(uint8_t) {}
    bool connect(const NimBLEAddress &) {
        connected = true;
        callbacks->onConnect(this);
        return true;
    }
    // The lock is gone. As in the library, the callback comes when isConnected() is false already.
    void loseLink() {
        connected = false;
        callbacks->onDisconnect(this);
    }
    int disconnect() {
        if (connected)
            loseLink();
        return 0;
    }
    bool isConnected() { return connected; }
    int getLastError() { return 0; }
    NimBLERemoteService *getService(const NimBLEUUID &) { return connected ? &service : nullptr; }

private:
    NimBLEClientCallbacks *callbacks = nullptr;
    bool connected = false;
};

inline NimBLERemoteDescriptor *NimBLERemoteCharacteristic::getDescriptor(const NimBLEUUID &) {
    if (client.whenDescriptorIsFound)
        client.whenDescriptorIsFound();
    return &descriptor;
}

inline bool NimBLERemoteCharacteristic::subscribe(bool, notify_callback) {
    subscribed = client.isConnected();
    const bool accepted = subscribed;
    if (client.whenSubscribed)
        client.whenSubscribed();
    return accepted;
}

inline bool NimBLERemoteCharacteristic::writeValue(const uint8_t *, size_t, bool) {
    writes++;
    return client.isConnected();
}

class NimBLEDevice {
public:
    static NimBLEScan *getScan() {
        static NimBLEScan scan;
        return &scan;
    }
    static NimBLEClient *createClient() { return &client(); }
    // The one client; the library never gives it back either.
    static NimBLEClient &client() {
        static NimBLEClient onlyClient;
        return onlyClient;
    }
};

#endif // TEST_SUPPORT_NIMBLE_DEVICE_H
