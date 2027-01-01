#ifndef ESP32_BLE_TRANSPORT_H
#define ESP32_BLE_TRANSPORT_H

#include <NimBLEDevice.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/timers.h>
#include "BleTransport.h"

// BleTransport on the NimBLE-Arduino library. Only one instance may exist: the
// library's notify callback is a plain function.
//
// The BLE stack is started and stopped by the caller (NimBLEDevice::init/deinit)
// around every command, so this class only touches the stack while it is up.
// Every blocking step has a time limit: connect() gives up after
// CONNECT_TIMEOUT_SECONDS, and a stalled service discovery is cut short by
// dropping the link after DISCOVERY_TIMEOUT_MS.
class Esp32BleTransport : public BleTransport,
                          public NimBLEAdvertisedDeviceCallbacks,
                          public NimBLEClientCallbacks {
public:
    Esp32BleTransport();
    ~Esp32BleTransport() override;

    void setListener(BleTransportListener *listener) override;
    void startScan(uint32_t durationSeconds) override;
    void stopScan() override;
    bool connect(const std::string &address) override;
    bool openLockChannel() override;
    void write(const std::string &fragment) override;
    void disconnect() override;
    void closeAtSessionEnd() override;

    void onResult(NimBLEAdvertisedDevice *advertisedDevice) override;
    void onConnect(NimBLEClient *client) override;
    void onDisconnect(NimBLEClient *client) override;

private:
    static constexpr uint8_t CONNECT_TIMEOUT_SECONDS = 5;
    static constexpr uint32_t DISCOVERY_TIMEOUT_MS = 10000;

    static void onNotifyFromLibrary(NimBLERemoteCharacteristic *characteristic, uint8_t *data, size_t length, bool isNotify);
    static int onGapEvent(struct ble_gap_event *event, void *arg);
    static void onDiscoveryTimeout(TimerHandle_t timer);

    NimBLEClient *clientForNextConnection();
    NimBLERemoteCharacteristic *discoverLockChannel();
    void startDiscoveryTimer();
    void stopDiscoveryTimer();

    BleTransportListener *listener = nullptr;
    NimBLEClient *bleClient = nullptr;
    // The open channel; null without one. Only the worker task uses it. The end of a link does not
    // clear it: the library keeps the characteristic until the worker connects again.
    NimBLERemoteCharacteristic *sendChar = nullptr;
    TimerHandle_t discoveryTimer;
    // The stack forgets GAP listeners whenever it restarts, so this is registered
    // again on every connect().
    ble_gap_event_listener gapListener = {};
    // Set by the task that ends a session, taken by onGapEvent() on the NimBLE host task.
    std::atomic<bool> sessionCloseRequested{false};
};

#endif // ESP32_BLE_TRANSPORT_H
