#include "Esp32BleTransport.h"
#include "BleLinkLog.h"
#include "eQ3.h"
#include "Log.h"

namespace {
BleTransportListener *notifyListener = nullptr;

// The library takes a plain function pointer for the end of a scan. It also
// calls it after stopScan(); the listener ignores that.
void onScanEnded(NimBLEScanResults results) {
    notifyListener->onScanComplete(results.getCount());
}

// NimBLE rejects a scan window longer than the interval (the old library let it
// through), so both are the same: scan continuously.
const uint16_t SCAN_INTERVAL_MS = 160;
const uint16_t SCAN_WINDOW_MS = 160;

// The descriptor that switches a characteristic's notifications on.
const uint16_t NOTIFY_SWITCH_UUID = 0x2902;
} // namespace

Esp32BleTransport::Esp32BleTransport() {
    discoveryTimer = xTimerCreate("bleDiscovery", pdMS_TO_TICKS(DISCOVERY_TIMEOUT_MS), pdFALSE, this,
                                  &Esp32BleTransport::onDiscoveryTimeout);
}

Esp32BleTransport::~Esp32BleTransport() {
    xTimerDelete(discoveryTimer, 0);
}

void Esp32BleTransport::setListener(BleTransportListener *newListener) {
    listener = newListener;
    notifyListener = newListener;
}

void Esp32BleTransport::startScan(uint32_t durationSeconds) {
    NimBLEScan *scan = NimBLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(this);
    // Passive: the lock's address and RSSI are in its advertisement. With an active scan,
    // NimBLE holds a connectable advertisement back until the scan response arrives, and
    // at a weak signal that response is often lost, so the lock showed up late or not at all.
    scan->setActiveScan(false);
    scan->setInterval(SCAN_INTERVAL_MS);
    scan->setWindow(SCAN_WINDOW_MS);
    if (!scan->start(durationSeconds, onScanEnded, false))
        Log::error("BLE", "scan_start_failed");
}

void Esp32BleTransport::stopScan() {
    NimBLEDevice::getScan()->stop();
}

bool Esp32BleTransport::connect(const std::string &address) {
    NimBLEClient *client = clientForNextConnection();
    sessionCloseRequested = false; // whatever the last connection was asked does not count for this one
    ble_gap_event_listener_register(&gapListener, &Esp32BleTransport::onGapEvent, this);
    // The lock has a public address.
    if (!client->connect(NimBLEAddress(address, BLE_ADDR_PUBLIC))) {
        Log::warning("BLE", "connect_failed", {{"nimble_error", client->getLastError()}});
        return false;
    }
    return true;
}

bool Esp32BleTransport::openLockChannel() {
    if (discoverLockChannel())
        return true;
    sendChar = recvChar = nullptr; // the caller drops the link
    return false;
}

void Esp32BleTransport::write(const std::string &fragment) {
    if (sendChar == nullptr) {
        Log::warning("BLE", "write_failed", {{"reason", "no_lock_channel"}});
        return;
    }
    if (!sendChar->writeValue((const uint8_t *) (fragment.c_str()), 16, true))
        Log::warning("BLE", "write_failed", {{"reason", "write_error"}});
}

void Esp32BleTransport::disconnect() {
    if (bleClient != nullptr)
        bleClient->disconnect();
}

void Esp32BleTransport::closeAtSessionEnd() {
    sessionCloseRequested = true; // before the call: the stack can report the end at once
    disconnect();
}

void Esp32BleTransport::onResult(NimBLEAdvertisedDevice *advertisedDevice) {
    listener->onDeviceFound(advertisedDevice->getAddress().toString(), advertisedDevice->getRSSI());
}

void Esp32BleTransport::onConnect(NimBLEClient *) {
    listener->onConnected();
}

void Esp32BleTransport::onDisconnect(NimBLEClient *) {
    sendChar = recvChar = nullptr;
    listener->onDisconnected();
}

void Esp32BleTransport::onNotifyFromLibrary(NimBLERemoteCharacteristic *, uint8_t *data, size_t length, bool) {
    notifyListener->onNotify(std::string((char *) data, length));
}

// The client is created on first use (the stack has to be running) and reused
// afterwards: NimBLEDevice::deinit(false) keeps it.
NimBLEClient *Esp32BleTransport::clientForNextConnection() {
    if (bleClient == nullptr) {
        bleClient = NimBLEDevice::createClient();
        bleClient->setClientCallbacks(this, false);
        bleClient->setConnectTimeout(CONNECT_TIMEOUT_SECONDS);
    }
    return bleClient;
}

// Finds the lock's characteristics and subscribes to its notifications.
// Returns false (after logging why) if any step fails; never leaves a null channel.
bool Esp32BleTransport::discoverLockChannel() {
    if (bleClient == nullptr || !bleClient->isConnected()) {
        Log::warning("BLE", "discovery_failed", {{"reason", "link_down"}});
        return false;
    }

    startDiscoveryTimer();
    NimBLERemoteService *comm = bleClient->getService(NimBLEUUID(BLE_UUID_SERVICE));
    if (comm != nullptr) {
        sendChar = comm->getCharacteristic(NimBLEUUID(BLE_UUID_WRITE)); // write buffer characteristic
        recvChar = comm->getCharacteristic(NimBLEUUID(BLE_UUID_READ));  // read buffer characteristic
    }
    // subscribe() also reports success when its own search for the switch fails, for example
    // because the link broke. So the switch is looked up first, while the timer still runs;
    // subscribe() reuses what was found.
    const bool switchFound = sendChar != nullptr && recvChar != nullptr &&
                             recvChar->getDescriptor(NimBLEUUID(NOTIFY_SWITCH_UUID)) != nullptr;
    const bool subscribed = switchFound && recvChar->subscribe(true, &Esp32BleTransport::onNotifyFromLibrary);
    stopDiscoveryTimer();

    // "unavailable", not "not found": the library also returns null when the search itself
    // failed, for example because the link broke.
    if (comm == nullptr)
        Log::warning("BLE", "discovery_failed",
                     {{"reason", "service_unavailable"}, {"nimble_error", bleClient->getLastError()}});
    else if (sendChar == nullptr || recvChar == nullptr)
        Log::warning("BLE", "discovery_failed", {{"reason", "characteristics_unavailable"}});
    else if (!switchFound)
        Log::warning("BLE", "discovery_failed", {{"reason", "notifications_unavailable"}});
    else if (!subscribed) // no nimble_error: the library does not set it for a failed write
        Log::warning("BLE", "discovery_failed", {{"reason", "subscribe_failed"}});
    return subscribed;
}

// Service discovery waits on the lock without a limit of its own. If the timer
// fires first it drops the link, which makes the waiting call return.
void Esp32BleTransport::startDiscoveryTimer() {
    xTimerStart(discoveryTimer, 0);
}

void Esp32BleTransport::stopDiscoveryTimer() {
    xTimerStop(discoveryTimer, 0);
}

void Esp32BleTransport::onDiscoveryTimeout(TimerHandle_t timer) {
    auto *self = static_cast<Esp32BleTransport *>(pvTimerGetTimerID(timer));
    Log::warning("BLE", "discovery_timeout");
    self->disconnect();
}

// Runs on the NimBLE host task for every GAP event of every connection. The
// client callbacks do not receive the disconnect reason, this does.
int Esp32BleTransport::onGapEvent(struct ble_gap_event *event, void *arg) {
    auto *self = static_cast<Esp32BleTransport *>(arg);
    if (event->type == BLE_GAP_EVENT_DISCONNECT)
        logLinkDown(event->disconnect.reason, self->sessionCloseRequested.exchange(false));
    return 0;
}
