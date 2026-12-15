#ifndef ESP32_BLE_TRANSPORT_H
#define ESP32_BLE_TRANSPORT_H

#include <BLEDevice.h>
#include "BleTransport.h"

// BleTransport on the ESP32 BLE Arduino library. Only one instance may exist:
// the library's notify callback is a plain function.
class Esp32BleTransport : public BleTransport,
                          public BLEAdvertisedDeviceCallbacks,
                          public BLEClientCallbacks {
public:
    Esp32BleTransport();

    void setListener(BleTransportListener *listener) override;
    void startScan(uint32_t durationSeconds) override;
    void stopScan() override;
    bool connect(const std::string &address) override;
    bool openLockChannel() override;
    void write(const std::string &fragment) override;
    void disconnect() override;

    void onResult(BLEAdvertisedDevice advertisedDevice) override;
    void onConnect(BLEClient *client) override;
    void onDisconnect(BLEClient *client) override;

private:
    static void onNotifyFromLibrary(BLERemoteCharacteristic *characteristic, uint8_t *data, size_t length, bool isNotify);

    BleTransportListener *listener = nullptr;
    BLEScan *bleScan;
    BLEClient *bleClient;
    BLERemoteCharacteristic *sendChar = nullptr;
    BLERemoteCharacteristic *recvChar = nullptr;
};

#endif // ESP32_BLE_TRANSPORT_H
