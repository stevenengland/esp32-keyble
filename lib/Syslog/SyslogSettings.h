#ifndef SYSLOG_SETTINGS_H
#define SYSLOG_SETTINGS_H

#include <cstddef>
#include "Log.h"

// Defaults of the optional SYSLOG_* settings. Include it after secrets.h.
// Without SYSLOG_HOST nothing is sent.
#ifndef SYSLOG_PORT
#define SYSLOG_PORT 514
#endif
#ifndef SYSLOG_LEVEL
#define SYSLOG_LEVEL "info"
#endif
#ifndef SYSLOG_APP_NAME
#define SYSLOG_APP_NAME "esp32-keyble"
#endif

namespace SyslogSettings {
constexpr bool isSame(const char *a, const char *b) {
    return *a == *b && (*a == '\0' || isSame(a + 1, b + 1));
}

// Trace is not accepted: raw lock data never leaves the board.
constexpr bool isLevel(const char *name) {
    return isSame(name, "error") || isSame(name, "warning") || isSame(name, "info") || isSame(name, "debug");
}

constexpr Log::Level level(const char *name) {
    return isSame(name, "error")     ? Log::Level::Error
           : isSame(name, "warning") ? Log::Level::Warning
           : isSame(name, "info")    ? Log::Level::Info
                                     : Log::Level::Debug;
}

// A name in the message header (RFC 5424): visible ASCII without spaces. A receiver may drop
// messages with any other name, and the bridge would not notice.
constexpr bool isVisibleAscii(const char *text) {
    return *text == '\0' || (*text > ' ' && *text < '\x7F' && isVisibleAscii(text + 1));
}

constexpr bool isHeaderName(const char *name, size_t length, size_t maxLength) {
    return length > 0 && length <= maxLength && isVisibleAscii(name);
}
} // namespace SyslogSettings

static_assert(SyslogSettings::isLevel(SYSLOG_LEVEL), "SYSLOG_LEVEL must be error, warning, info or debug, in quotes");
static_assert(SyslogSettings::isHeaderName(SYSLOG_APP_NAME, sizeof(SYSLOG_APP_NAME) - 1, 48),
              "SYSLOG_APP_NAME must be 1 to 48 visible ASCII characters without spaces");
#ifdef SYSLOG_HOSTNAME
static_assert(SyslogSettings::isHeaderName(SYSLOG_HOSTNAME, sizeof(SYSLOG_HOSTNAME) - 1, 255),
              "SYSLOG_HOSTNAME must be 1 to 255 visible ASCII characters without spaces");
#endif
#ifdef SYSLOG_HOST
static_assert(sizeof(SYSLOG_HOST) > 1, "SYSLOG_HOST is empty: remove the line to send nothing");
#endif

#endif // SYSLOG_SETTINGS_H
