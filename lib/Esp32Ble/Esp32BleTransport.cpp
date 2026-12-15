#include "Esp32BleTransport.h"
#include "eQ3.h"
#include "Log.h"

namespace {
BleTransportListener *notifyListener = nullptr;
} // namespace

Esp32BleTransport::Esp32BleTransport() {
    bleScan = BLEDevice::getScan();
    bleScan->setAdvertisedDeviceCallbacks(this);
    bleScan->setActiveScan(true);
    bleScan->setInterval(160);
    bleScan->setWindow(200);

    bleClient = BLEDevice::createClient();
    bleClient->setClientCallbacks(this);
}

void Esp32BleTransport::setListener(BleTransportListener *newListener) {
    listener = newListener;
    notifyListener = newListener;
}

void Esp32BleTransport::startScan(uint32_t durationSeconds) {
    bleScan->start(durationSeconds, nullptr, false);
}

void Esp32BleTransport::stopScan() {
    bleScan->stop();
}

bool Esp32BleTransport::connect(const std::string &address) {
    return bleClient->connect(BLEAddress(address), BLE_ADDR_TYPE_PUBLIC);
}

void Esp32BleTransport::openLockChannel() {
    // The library returns nullptr (never throws) for a service or characteristic the lock did not report.
    BLERemoteService *comm = bleClient->getService(BLEUUID(BLE_UUID_SERVICE));
    if (comm == nullptr) {
        abandonLockChannel("lock service not found");
        return;
    }
    sendChar = comm->getCharacteristic(BLEUUID(BLE_UUID_WRITE)); // write buffer characteristic
    recvChar = comm->getCharacteristic(BLEUUID(BLE_UUID_READ));  // read buffer characteristic
    if (sendChar == nullptr || recvChar == nullptr) {
        abandonLockChannel("lock characteristics not found");
        return;
    }
    recvChar->registerForNotify(&Esp32BleTransport::onNotifyFromLibrary);
}

void Esp32BleTransport::write(const std::string &fragment) {
    BLERemoteCharacteristic *target = sendChar; // onDisconnect may clear sendChar on the BLE task
    if (target == nullptr) {
        Log::line("# BLE: write dropped, lock channel is not open");
        return;
    }
    target->writeValue((uint8_t *) (fragment.c_str()), 16, true);
}

void Esp32BleTransport::disconnect() {
    bleClient->disconnect();
}

void Esp32BleTransport::abandonLockChannel(const char *reason) {
    sendChar = recvChar = nullptr;
    Log::line(std::string("# BLE: ") + reason + ", disconnecting");
    bleClient->disconnect();
}

void Esp32BleTransport::onResult(BLEAdvertisedDevice advertisedDevice) {
    listener->onDeviceFound(advertisedDevice.getAddress().toString(), advertisedDevice.getRSSI());
}

void Esp32BleTransport::onConnect(BLEClient *) {
    listener->onConnected();
}

void Esp32BleTransport::onDisconnect(BLEClient *) {
    listener->onDisconnected();
    sendChar = recvChar = nullptr;
}

void Esp32BleTransport::onNotifyFromLibrary(BLERemoteCharacteristic *, uint8_t *data, size_t length, bool) {
    notifyListener->onNotify(std::string((char *) data, length));
}
