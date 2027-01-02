#ifndef BRIDGE_SETTINGS_H
#define BRIDGE_SETTINGS_H

// Default of the optional setting of the bridge. Include it after secrets.h.
#ifndef STATUS_CHECK_INTERVAL_MIN
#define STATUS_CHECK_INTERVAL_MIN 60
#endif

static_assert(STATUS_CHECK_INTERVAL_MIN == 0 ||
                  (STATUS_CHECK_INTERVAL_MIN >= 5 && STATUS_CHECK_INTERVAL_MIN <= 10080 &&
                   static_cast<int>(STATUS_CHECK_INTERVAL_MIN) == STATUS_CHECK_INTERVAL_MIN),
              "STATUS_CHECK_INTERVAL_MIN must be 0 (no checks, no retries) or 5 to 10080 whole minutes");

#endif // BRIDGE_SETTINGS_H
