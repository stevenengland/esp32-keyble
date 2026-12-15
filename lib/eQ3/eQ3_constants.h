//
// Created by marius on 12/17/18.
//

#ifndef DOOR_OPENER_CONST_H
#define DOOR_OPENER_CONST_H

#include <cstdint>
#include <string>

typedef enum {
    DISCONNECTED = 0,
    SCANNING = 1,
    FOUND = 2,
    CONNECTING = 3,
    CONNECTED = 4,
    NONCES_EXCHANGED = 5
} ConnectionState;

typedef struct {
    char user_id;
    std::string user_key;
    std::string local_session_nonce;
    std::string remote_session_nonce;
    uint16_t local_security_counter = 1;
    uint16_t remote_security_counter = 0;
    ConnectionState connectionState = DISCONNECTED;
} ClientState;

typedef enum {
    LOCK = 0,
    UNLOCK = 1,
    OPEN = 2
} CommandType;

typedef enum {
    UNKNOWN = 0,
    MOVING = 1,
    UNLOCKED = 2,
    LOCKED = 3,
    OPENED = 4
} LockStatus;

// Stand-ins for a lock status while no real one is known (see LockReport).
const int LOCK_STATUS_AWAITING_ANSWER = -1; // a request is out, the lock has not answered yet
const int LOCK_STATUS_TIMED_OUT = 9;        // the caller gave up waiting for the answer

#endif //DOOR_OPENER_CONST_H
