#ifndef DOOR_OPENER_BLE_LINK_LOG_H
#define DOOR_OPENER_BLE_LINK_LOG_H

// Logs why the Bluetooth link to the lock ended. reason is NimBLE's number for it;
// closedAtSessionEnd says that the bridge asked to close this link because its
// session was over. Apart from the transport, so that the native tests can build it.
void logLinkDown(int reason, bool closedAtSessionEnd);

#endif // DOOR_OPENER_BLE_LINK_LOG_H
