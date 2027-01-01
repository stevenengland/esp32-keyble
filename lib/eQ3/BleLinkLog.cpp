#include "BleLinkLog.h"
#include "Log.h"

#include <stdio.h>

namespace {
// NimBLE reports HCI error codes as 0x200 + code.
const int HCI_ERROR_BASE = 0x200;
const int HCI_LOCAL_HOST_TERMINATED = 0x16;

const char *describeHciError(int reason) {
    switch (reason - HCI_ERROR_BASE) {
        case 0x08: return "connection timeout";
        case 0x13: return "remote user terminated";
        case HCI_LOCAL_HOST_TERMINATED: return "local host terminated";
        case 0x3E: return "failed to establish";
        default: return "see Bluetooth HCI error codes";
    }
}
} // namespace

void logLinkDown(int reason, bool closedAtSessionEnd) {
    // Below the base the number is an error of NimBLE itself, not an HCI code.
    if (reason < HCI_ERROR_BASE) {
        Log::warning("BLE", "link_lost", {{"reason", reason}});
        return;
    }
    char hciCode[8];
    snprintf(hciCode, sizeof(hciCode), "0x%02X", reason - HCI_ERROR_BASE);
    // The bridge closes the link itself at the end of every session, so that is no warning.
    // The reason alone does not show it: the stack and the bridge also end a link that
    // failed from this side.
    const bool routine = closedAtSessionEnd && reason - HCI_ERROR_BASE == HCI_LOCAL_HOST_TERMINATED;
    auto *log = routine ? Log::info : Log::warning;
    log("BLE", routine ? "link_closed" : "link_lost",
        {{"reason", reason}, {"hci", hciCode}, {"cause", describeHciError(reason)}});
}
