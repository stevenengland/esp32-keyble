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

    JsonObject components;
    components.add("lock", lock);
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
