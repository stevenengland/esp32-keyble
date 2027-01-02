#ifndef HOME_ASSISTANT_SETTINGS_H
#define HOME_ASSISTANT_SETTINGS_H

// Defaults of the optional HA_* settings, and of the version that the build gives. Include it after secrets.h.
#ifndef HA_DISCOVERY
#define HA_DISCOVERY 1
#endif
#ifndef HA_DISCOVERY_PREFIX
#define HA_DISCOVERY_PREFIX "homeassistant"
#endif
#ifndef HA_DEVICE_NAME
#define HA_DEVICE_NAME "eQ-3 Smart Lock"
#endif
#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "unknown"
#endif

namespace HomeAssistantSettings {
// The sign of char differs between the compilers, so it is compared without one.
constexpr bool isControl(char character) {
    return static_cast<unsigned char>(character) < 0x20 || character == 0x7F;
}

constexpr bool hasNoControls(const char *text) {
    return *text == '\0' || (!isControl(*text) && hasNoControls(text + 1));
}

// No wildcard, and no slash at the end: the bridge adds its own.
constexpr bool isTopicRest(const char *text) {
    return *text == '\0' || (*text != '+' && *text != '#' && !(*text == '/' && text[1] == '\0') && isTopicRest(text + 1));
}

constexpr bool isTopicPrefix(const char *text) {
    return *text != '\0' && hasNoControls(text) && isTopicRest(text);
}

constexpr bool isDeviceName(const char *text) {
    return *text != '\0' && hasNoControls(text);
}
} // namespace HomeAssistantSettings

static_assert(HA_DISCOVERY == 0 || HA_DISCOVERY == 1, "HA_DISCOVERY must be 0 or 1");
static_assert(HomeAssistantSettings::isTopicPrefix(HA_DISCOVERY_PREFIX),
              "HA_DISCOVERY_PREFIX must be a topic without +, # or a slash at its end");
static_assert(HomeAssistantSettings::isDeviceName(HA_DEVICE_NAME),
              "HA_DEVICE_NAME must not be empty or hold control characters");

#endif // HOME_ASSISTANT_SETTINGS_H
