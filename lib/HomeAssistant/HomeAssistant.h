#ifndef HOME_ASSISTANT_H
#define HOME_ASSISTANT_H

#include <string>
#include <vector>
#include "BridgePorts.h"

// Describes the lock to Home Assistant (2024.11 or newer), which then shows it as one device without
// any YAML. This is the only place that knows Home Assistant's message format.
namespace HomeAssistant {
struct Settings {
    bool discovery;              // false: the message is empty, which removes the device
    std::string discoveryPrefix; // the topic below which Home Assistant looks for devices
    std::string deviceName;
    std::string lockAddress;     // like "00:1a:22:aa:bb:cc"
    std::string mqttTopic;       // the one the bridge's own topics are below
    std::string firmwareVersion;
};

// The message to publish after every connect. None when the lock's address is not valid: the device
// would get an identity that it loses as soon as the address is corrected.
std::vector<RetainedMessage> discoveryMessages(const Settings &settings);
} // namespace HomeAssistant

#endif // HOME_ASSISTANT_H
