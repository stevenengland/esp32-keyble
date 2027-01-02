#include "HomeAssistant.h"
#include <algorithm>

namespace HomeAssistant {
namespace {
const char *const MODEL = "eQ-3 Smart Lock";

// A JSON object that is written as its members are added. Texts must not need escaping.
class JsonObject {
public:
    JsonObject &add(const char *name, const std::string &text) { return addWritten(name, '"' + text + '"'); }
    JsonObject &add(const char *name, const JsonObject &object) { return addWritten(name, object.json()); }
    JsonObject &addNull(const char *name) { return addWritten(name, "null"); }
    std::string json() const { return '{' + members + '}'; }

private:
    JsonObject &addWritten(const char *name, const std::string &value) {
        if (!members.empty())
            members += ',';
        members += '"' + std::string(name) + "\":" + value;
        return *this;
    }

    std::string members;
};

std::string deviceDescription(const std::string &deviceId, const Settings &settings) {
    JsonObject device;
    device.add("identifiers", deviceId).add("name", settings.deviceName).add("model", MODEL);
    JsonObject origin;
    origin.add("name", "esp32-keyble");

    JsonObject lock;
    lock.add("platform", "lock")
        .add("unique_id", deviceId + "_lock")
        .addNull("name")
        .add("command_topic", settings.mqttTopic + "/command")
        .add("payload_lock", "3")
        .add("payload_unlock", "2")
        .add("payload_open", "4")
        .add("state_topic", settings.mqttTopic + "/lock_state")
        .add("state_locked", "locked")
        .add("state_unlocked", "unlocked")
        .add("state_open", "open")
        .add("payload_reset", "unknown");

    // In this class "on" means low, and the bridge publishes "true" for a good battery.
    JsonObject battery;
    battery.add("platform", "binary_sensor")
        .add("unique_id", deviceId + "_battery")
        .add("name", "Battery")
        .add("device_class", "battery")
        .add("state_topic", settings.mqttTopic + "/battery")
        .add("payload_on", "false")
        .add("payload_off", "true");

    JsonObject signal;
    signal.add("platform", "sensor")
        .add("unique_id", deviceId + "_signal")
        .add("name", "Bluetooth signal")
        .add("device_class", "signal_strength")
        .add("unit_of_measurement", "dBm")
        .add("entity_category", "diagnostic")
        .add("state_topic", settings.mqttTopic + "/rssi");

    JsonObject busy;
    busy.add("platform", "binary_sensor")
        .add("unique_id", deviceId + "_busy")
        .add("name", "Busy")
        .add("entity_category", "diagnostic")
        .add("state_topic", settings.mqttTopic + "/task")
        .add("payload_on", "working")
        .add("payload_off", "waiting");

    JsonObject refresh;
    refresh.add("platform", "button")
        .add("unique_id", deviceId + "_refresh")
        .add("name", "Refresh status")
        .add("command_topic", settings.mqttTopic + "/command")
        .add("payload_press", "1");

    JsonObject components;
    components.add("lock", lock)
        .add("battery", battery)
        .add("signal", signal)
        .add("busy", busy)
        .add("refresh", refresh);
    return JsonObject()
        .add("device", device)
        .add("origin", origin)
        .add("availability_topic", settings.mqttTopic + "/availability")
        .add("payload_available", "online")
        .add("payload_not_available", "offline")
        .add("components", components)
        .json();
}
} // namespace

std::vector<RetainedMessage> discoveryMessages(const Settings &settings) {
    std::string address = settings.lockAddress;
    address.erase(std::remove(address.begin(), address.end(), ':'), address.end());
    const std::string deviceId = "keyble_" + address;
    return {{settings.discoveryPrefix + "/device/" + deviceId + "/config", deviceDescription(deviceId, settings)}};
}
} // namespace HomeAssistant
