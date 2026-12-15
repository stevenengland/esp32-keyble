#include <cassert>
#include <cstdlib>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <ctime>
#include <sstream>
#include "eQ3.h"
#include "eQ3_util.h"
#include "Log.h"
using namespace std;

#define SEMAPHORE_WAIT_TIME_MS 10000
// The worker may be inside a blocking connect (5 s timeout) when a session end is requested.
#define END_SESSION_WAIT_MS 7000
#define RESEND_AFTER_SECONDS 5
#define SCAN_SECONDS 25

// -----------------------------------------------------------------------------
// --[ctor]---------------------------------------------------------------------
// -----------------------------------------------------------------------------
eQ3::eQ3(BleTransport &transport, Clock &clock, std::function<uint32_t()> random,
         std::string ble_address, std::string user_key, unsigned char user_id)
    : transport(transport), clock(clock), random(random) {
    state.user_key = hexstring_to_string(user_key);
    state.user_id = user_id;

    this->address = ble_address;
    transport.setListener(this);
}

time_t eQ3::nowSeconds() {
    return clock.millis() / 1000;
}

// -----------------------------------------------------------------------------
// --[hand-over]----------------------------------------------------------------
// -----------------------------------------------------------------------------
// Everything that changes the connection state happens on the worker task, inside
// poll(). Other tasks only hand work over:
// - the BLE stack's task raises events: small plain records in a bounded queue that
//   never waits and never allocates, because that task must not be held up;
// - the Arduino loop task posts requests (commands, endSession): closures in an inbox
//   behind a mutex that is only held to append or to take the whole batch.
// No lock is held while talking to the BLE stack.
void eQ3::raise(const BleEvent &event) {
    if (!events.push(&event))
        Log::line("# BLE event queue full: event dropped");
}

void eQ3::post(std::function<void()> work) {
    MutexLock lock(inboxMutex, SEMAPHORE_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        Log::line("# Mutex timeout: request dropped");
        return;
    }
    inbox.push_back(std::move(work));
    hasRequests = true;
}

// Events first: they happened before any request that is still waiting.
void eQ3::runPostedWork() {
    BleEvent event;
    while (events.pop(&event))
        handle(event);

    if (!hasRequests)
        return; // keeps the idle worker off the mutex
    std::deque<std::function<void()>> batch;
    {
        MutexLock lock(inboxMutex, SEMAPHORE_WAIT_TIME_MS);
        if (!lock.isHeld()) {
            Log::line("# Mutex timeout: inbox not read");
            return;
        }
        batch.swap(inbox);
        hasRequests = false;
    }
    for (auto &work : batch)
        work();
}

void eQ3::handle(const BleEvent &event) {
    switch (event.type) {
        case BleEvent::CONNECTED:
            handleConnected();
            break;
        case BleEvent::DISCONNECTED:
            handleDisconnected();
            break;
        case BleEvent::DEVICE_FOUND:
            handleDeviceFound(event.value);
            break;
        case BleEvent::SCAN_COMPLETE:
            handleScanComplete(event.value);
            break;
        case BleEvent::NOTIFY:
            handleNotify(std::string(event.data, event.length));
            break;
    }
}

// -----------------------------------------------------------------------------
// --[BleTransportListener]------------------------------------------------------
// -----------------------------------------------------------------------------
// Called on the BLE stack's task: raise an event, poll() handles it.
void eQ3::onConnected() {
    BleEvent event = {};
    event.type = BleEvent::CONNECTED;
    raise(event);
}

void eQ3::onDisconnected() {
    BleEvent event = {};
    event.type = BleEvent::DISCONNECTED;
    raise(event);
}

void eQ3::onDeviceFound(const std::string &foundAddress, int rssi) {
    if (foundAddress != address)
        return; // every advertisement nearby arrives here; only the lock's matters
    BleEvent event = {};
    event.type = BleEvent::DEVICE_FOUND;
    event.value = rssi;
    raise(event);
}

void eQ3::onScanComplete(int devicesSeen) {
    BleEvent event = {};
    event.type = BleEvent::SCAN_COMPLETE;
    event.value = devicesSeen;
    raise(event);
}

void eQ3::onNotify(const std::string &data) {
    BleEvent event = {};
    event.type = BleEvent::NOTIFY;
    if (data.length() > sizeof(event.data)) {
        Log::line("# Notification too long, dropped: " + Log::decimal((int) data.length()) + " bytes");
        return;
    }
    event.length = (uint8_t) data.length();
    data.copy(event.data, data.length());
    raise(event);
}

void eQ3::handleConnected() {
    Log::line("# Connecting...");
    state.connectionState = CONNECTING;
}

void eQ3::handleDisconnected() {
    Log::line("# Disconnected!");
    resetConnection();
}

void eQ3::resetConnection() {
    state.connectionState = DISCONNECTED;
    recvFragments.clear();
    sendQueue = std::queue<eQ3Message::MessageFragment>(); // clear queue
    ackQueue = std::queue<eQ3Message::MessageFragment>();
    queue.clear();
}

// -----------------------------------------------------------------------------
// --[poll]---------------------------------------------------------------------
// -----------------------------------------------------------------------------
bool eQ3::poll() {
    // end task when disconnected?
    //if (state.connectionState == DISCONNECTED)
    //    return false;
    runPostedWork();
    if (state.connectionState == SCANNING && scanEnded) {
        Log::line("# Lock not found, other devices seen: " + Log::decimal(otherDevicesInScan) + " - scanning again");
        startScan();
    } else if (state.connectionState == FOUND) {
        Log::line("# Connecting in tick");
        transport.connect(address);
    } else if (state.connectionState == CONNECTING) {
        Log::line("# Connected in tick");
        if (transport.openLockChannel()) {
            lastActivity = nowSeconds();
            state.connectionState = CONNECTED;
            auto queueFunc = queue.find(CONNECTED);
            if (queueFunc != queue.end()) {
                auto pendingStep = std::move(queueFunc->second);
                queue.erase(queueFunc);
                pendingStep();
            }
        } else {
            Log::line("# Lock channel could not be opened, dropping the connection");
            resetConnection();
            transport.disconnect();
        }
    } else {
        sendPendingAcks();
        sendNextFragment();
        lastActivity = nowSeconds();
    }
    // TODO disconnect if no answer for long time?
    return true;
}

// -----------------------------------------------------------------------------
// --[handleDeviceFound]--------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::handleDeviceFound(int rssi) {
    // Advertisements that arrive after the scan was stopped or the session ended are stale.
    if (state.connectionState == SCANNING) {
        Log::line("# Found device: " + address);
        Log::line("# RSSI: " + Log::decimal(rssi));
        _RSSI = rssi;
        transport.stopScan();
        state.connectionState = FOUND;
    }
}

// -----------------------------------------------------------------------------
// --[handleScanComplete]------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::handleScanComplete(int devicesSeen) {
    if (state.connectionState != SCANNING)
        return; // the lock was found (or the link is up) - nothing is missed
    otherDevicesInScan = devicesSeen;
    scanEnded = true;
}

// -----------------------------------------------------------------------------
// --[setOnStatusChange]--------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::setOnStatusChange(std::function<void(LockStatus)> cb) {
    post([this, cb] { onStatusChange = cb; });
}

// -----------------------------------------------------------------------------
// --[exchangeNonces]-----------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::exchangeNonces() {
    state.local_session_nonce.clear();
    for (int i = 0; i < 8; i++)
        state.local_session_nonce.append(1, random());
    auto msg = std::make_shared<eQ3Message::Connection_Request_Message>();
    Log::line("# Nonce exchange");
    sendMessage(msg);
}

// -----------------------------------------------------------------------------
// --[connect]------------------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::connect() {
    state.connectionState = SCANNING;
    startScan();
    Log::line("# Searching ...");
}

void eQ3::startScan() {
    scanEnded = false;
    transport.startScan(SCAN_SECONDS);
}

// -----------------------------------------------------------------------------
// --[disconnect]---------------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::disconnect() {
    transport.disconnect();
}

// -----------------------------------------------------------------------------
// --[endSession]---------------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::endSession() {
    sessionEnded.wait(0); // a notification left behind by an earlier call that gave up waiting
    post([this] { handleEndSession(); });
    // The caller powers the BLE stack down next, so give the worker the time to close the link.
    if (!sessionEnded.wait(END_SESSION_WAIT_MS))
        Log::line("# Worker did not end the session in time");
}

void eQ3::handleEndSession() {
    if (state.connectionState == SCANNING)
        transport.stopScan();
    else if (state.connectionState >= CONNECTING)
        transport.disconnect();
    resetConnection();
    sessionEnded.notify();
}

// -----------------------------------------------------------------------------
// --[sendMessage]--------------------------------------------------------------
// -----------------------------------------------------------------------------
bool eQ3::sendMessage(std::shared_ptr<eQ3Message::Message> msg) {
    std::string data;
    if (msg->isSecure()) {
        if (state.connectionState < NONCES_EXCHANGED) {
            // TODO check if slot for nonces_exchanged is already set?
            queue.insert(make_pair(NONCES_EXCHANGED,[this,msg]{
                Log::line("# sendMessage called again...");
                sendMessage(msg);
            }));
            exchangeNonces();
            return true;
        }

        string padded_data;
        padded_data.append(msg->encode(&state));
        int pad_to = generic_ceil(padded_data.length(), 15, 8);
        if (pad_to > padded_data.length())
            padded_data.append(pad_to - padded_data.length(), 0);
        data.append(1, msg->id);
        data.append(crypt_data(padded_data, msg->id, state.remote_session_nonce, state.local_security_counter, state.user_key));
        data.append(1, (char) (state.local_security_counter >> 8));
        data.append(1, (char) state.local_security_counter);
        data.append(compute_auth_value(padded_data, msg->id, state.remote_session_nonce, state.local_security_counter, state.user_key));
        state.local_security_counter++;
    } else {
        if (state.connectionState < CONNECTED) {
            // TODO check if slot for connected is already set?
            queue.insert(make_pair(CONNECTED,[this,msg]{
                sendMessage(msg);
            }));
            connect();
            return true;
        }
        data.append(1, msg->id);
        data.append(msg->encode(&state));
    }
    // fragment
    int chunks = data.length() / 15;
    if (data.length() % 15 > 0)
        chunks += 1;
    for (int i = 0; i < chunks; i++) {
        eQ3Message::MessageFragment frag;
        frag.data.append(1, (i ? 0 : 0x80) + (chunks - 1 - i)); // fragment status byte
        frag.data.append(data.substr(i * 15, 15));
        if (frag.data.length() < 16)
            frag.data.append(16 - (frag.data.length() % 16), 0);  // padding
        sendQueue.push(frag);
    }
    Log::line("# sendMessage end.");
    return true;
}

// -----------------------------------------------------------------------------
// --[handleNotify]-------------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::handleNotify(const std::string &data) {
    eQ3Message::MessageFragment frag;
    lastActivity = nowSeconds();
    frag.data = data;
    recvFragments.push_back(frag);
    Log::line("# Fragment Data: " + string_to_hex(frag.data));
    if (frag.isLast()) {
        if (!sendQueue.empty())
            sendQueue.pop();
        // concat message
        std::stringstream ss;
        auto msgtype = recvFragments.front().getType();
        for (auto &received_fragment : recvFragments) {
            ss << received_fragment.getData();
        }
        std::string msgdata = ss.str();
        recvFragments.clear();
        if (eQ3Message::Message::isTypeSecure(msgtype)) {
            auto msg_security_counter = static_cast<uint16_t>(msgdata[msgdata.length() - 6]);
            msg_security_counter <<= 8;
            msg_security_counter += msgdata[msgdata.length() - 5];
            if (msg_security_counter <= state.remote_security_counter) {
                Log::line("# Msg. security counter: " + Log::decimal(msg_security_counter));
                Log::line("# Security counter: " + Log::decimal(state.remote_security_counter));
                Log::line("# Falscher remote counter");
                return;
            }
            state.remote_security_counter = msg_security_counter;
            string msg_auth_value = msgdata.substr(msgdata.length() - 4, 4);
            Log::line("# Auth value: " + string_to_hex(msg_auth_value));
            std::string decrypted = crypt_data(msgdata.substr(1, msgdata.length() - 7), msgtype, state.local_session_nonce, state.remote_security_counter, state.user_key);
            Log::line("# Crypted data: " + string_to_hex(msgdata.substr(1, msgdata.length() - 7)));
            std::string computed_auth_value = compute_auth_value(decrypted, msgtype, state.local_session_nonce, state.remote_security_counter, state.user_key);
            if (msg_auth_value != computed_auth_value) {
                Log::line("# Auth value mismatch");
                return;
            }
            msgdata = decrypted;
            Log::line("# Decrypted: " + string_to_hex(msgdata));
        }

        switch (msgtype) {
            case 0: // fragment ack: the fragment it acknowledges was removed above
                return;

            case 0x81: // answer with security
                // TODO call callback to user that pairing succeeded
                Log::line("# Answer with security...");
                break;

            case 0x01: // answer without security
                // TODO report error
                Log::line("# Answer without security...");
                break;

            case 0x05: {
                // status changed notification
                Log::line("# Status changed notification");
                // TODO request status
                auto message = std::make_shared<eQ3Message::StatusRequestMessage>();
                sendMessage(message);
                break;
            }

            case 0x03: {
                // connection info message
                eQ3Message::Connection_Info_Message message;
                message.data = msgdata;
                state.user_id = message.getUserId();
                state.remote_session_nonce = message.getRemoteSessionNonce();
                assert(state.remote_session_nonce.length() == 8);
                state.local_security_counter = 1;
                state.remote_security_counter = 0;
                state.connectionState = NONCES_EXCHANGED;

                Log::line("# Nonce exchanged");
                auto queueFunc = queue.find(NONCES_EXCHANGED);
                if (queueFunc != queue.end()) {
                    auto pendingStep = std::move(queueFunc->second);
                    queue.erase(queueFunc);
                    pendingStep();
                }
                return;
            }

            case 0x83: {
                // status info
                eQ3Message::Status_Info_Message message;
                message.data = msgdata;
                Log::line("# New state: " + Log::decimal(message.getLockStatus()));
                _LockStatus = message.getLockStatus();
                raw_data = message.data;
                //onStatusChange((LockStatus)message.getLockStatus()); // BUG: löst einen Reset aus!!
                break;
            }

            default:
            /*case 0x8f: */{ // user info
                Log::line("# User info");
                return;
            }
        }

    } else {
        // create ack
        Log::line("# send Ack ");
        ackQueue.push(eQ3Message::FragmentAckMessage(frag.getStatusByte()));
    }
}

// -----------------------------------------------------------------------------
// --[pairingRequest]-----------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::pairingRequest(std::string cardkey) {
    post([this, cardkey] { sendPairingRequest(cardkey); });
}

void eQ3::sendPairingRequest(const std::string &cardkey) {
    if (state.connectionState < NONCES_EXCHANGED) {
        // TODO check if slot for nonces_exchanged is already set?

        // TODO callback when pairing finished, or make blocking?
        queue.insert(make_pair(NONCES_EXCHANGED,[this,cardkey]{
            sendPairingRequest(cardkey);
        }));
        Log::line("# Pairing request");
        exchangeNonces();
        return;
    }
    auto message = std::make_shared<eQ3Message::PairingRequestMessage>();
    //return concatenated_array([data.user_id], padded_array(data.encrypted_pair_key, 22, 0), integer_to_byte_array(data.security_counter, 2), data.authentication_value);
    message->data.append(1, state.user_id);
    Log::line("#Message id: " + Log::decimal((int) message->id));

    // enc pair key
    assert(state.remote_session_nonce.length() == 8);
    assert(state.user_key.length() == 16);

    std::string card_key = hexstring_to_string(cardkey);

    string encrypted_pair_key = crypt_data(state.user_key, 0x04, state.remote_session_nonce, state.local_security_counter, card_key);
    if (encrypted_pair_key.length() < 22)
        encrypted_pair_key.append(22 - encrypted_pair_key.length(), 0);
    assert(encrypted_pair_key.length() == 22);
    message->data.append(encrypted_pair_key);

    // counter
    message->data.append(1, (char) (state.local_security_counter >> 8));
    message->data.append(1, (char) (state.local_security_counter));

    // auth value
    string extra;
    extra.append(1, state.user_id);
    extra.append(state.user_key);
    if (extra.length() < 23)
        extra.append(23 - extra.length(), 0);
    assert(extra.length() == 23);
    string auth_value = compute_auth_value(extra, 0x04, state.remote_session_nonce, state.local_security_counter, card_key);
    message->data.append(auth_value);
    assert(message->data.length() == 29);
    sendMessage(message);
}

// -----------------------------------------------------------------------------
// --[sendNextFragment]---------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::sendNextFragment() {
    if (sendQueue.empty())
        return;
    // A fragment the lock has not answered within RESEND_AFTER_SECONDS is written again.
    // Resends are not capped: the bridge gives up on a request after its own timeout, and a
    // disconnect clears the send queue, so a lock that stays silent cannot keep this running.
    if (sendQueue.front().sent && nowSeconds() - sendQueue.front().timeSent < RESEND_AFTER_SECONDS)
        return;
    sendQueue.front().sent = true;
    string data = sendQueue.front().data;
    sendQueue.front().timeSent = nowSeconds();
    Log::line("# Sending actual fragment: " + string_to_hex(data));
    assert(data.length() == 16);
    transport.write(data);
}

void eQ3::sendPendingAcks() {
    while (!ackQueue.empty()) {
        Log::line("# Sending fragment ack: " + string_to_hex(ackQueue.front().data));
        transport.write(ackQueue.front().data);
        ackQueue.pop();
    }
}

void eQ3::sendCommand(CommandType command) {
    post([this, command] { sendMessage(std::make_shared<eQ3Message::CommandMessage>(command)); });
}

void eQ3::unlock() {
    sendCommand(UNLOCK);
}

void eQ3::lock() {
    sendCommand(LOCK);
}

void eQ3::open() {
    sendCommand(OPEN);
}

void eQ3::updateInfo() {
    post([this] { sendMessage(std::make_shared<eQ3Message::StatusRequestMessage>()); });
}
