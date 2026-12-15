#include "Esp32BleTransport.h"
#include "eQ3.h"

namespace {
BleTransportListener *notifyListener = nullptr;

// The library takes a plain function pointer for the end of a scan.
void onScanEnded(BLEScanResults results) {
    notifyListener->onScanComplete(results.getCount());
}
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
    bleScan->start(durationSeconds, onScanEnded, false);
}

void Esp32BleTransport::stopScan() {
    bleScan->stop();
}

bool Esp32BleTransport::connect(const std::string &address) {
    return bleClient->connect(BLEAddress(address), BLE_ADDR_TYPE_PUBLIC);
}

bool Esp32BleTransport::openLockChannel() {
    BLERemoteService *comm = bleClient->getService(BLEUUID(BLE_UUID_SERVICE));
    if (comm == nullptr)
        return false;
    sendChar = comm->getCharacteristic(BLEUUID(BLE_UUID_WRITE)); // write buffer characteristic
    recvChar = comm->getCharacteristic(BLEUUID(BLE_UUID_READ));  // read buffer characteristic
    if (sendChar == nullptr || recvChar == nullptr) {
        sendChar = recvChar = nullptr;
        return false;
    }
    recvChar->registerForNotify(&Esp32BleTransport::onNotifyFromLibrary);
    return true;
}

void Esp32BleTransport::write(const std::string &fragment) {
    sendChar->writeValue((uint8_t *) (fragment.c_str()), 16, true);
}

void Esp32BleTransport::disconnect() {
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
