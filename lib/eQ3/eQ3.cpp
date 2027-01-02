#include <cassert>
#include <cstdlib>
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
#define RESEND_AFTER_SECONDS 5
#define SCAN_SECONDS 25
#define REPORT_WAIT_TIME_MS 100

namespace {
void logMutexTimeout(const char *skipped) {
    Log::error("Lock", "mutex_timeout", {{"skipped", skipped}});
}
} // namespace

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
// --[BLE stack events]----------------------------------------------------------
// -----------------------------------------------------------------------------
// The callbacks run on the BLE stack's task and must not wait for the worker (it holds
// the mutex while it connects, and the stack reports the connection meanwhile). They
// only set flags; applyBleEvents() turns them into state changes on the task that
// holds the mutex, so the queues are never touched from the BLE task.
void eQ3::onConnected() {
    linkUp = true;
}

void eQ3::onDisconnected() {
    linkLost = true;
}

// The caller holds the mutex.
void eQ3::applyBleEvents() {
    // A link that dropped wins over one reported as up before: the session is over.
    bool lost = linkLost.exchange(false);
    bool up = linkUp.exchange(false);
    if (lost) {
        Log::debug("BLE", "link_down");
        resetConnection();
    } else if (up) {
        Log::debug("BLE", "link_up");
        state.connectionState = CONNECTING;
    }
    if (lockSeen.exchange(false) && state.connectionState == SCANNING) {
        lastReport.rssi = lockRssi;
        lastReport.rssiMeasured = true;
        state.connectionState = FOUND;
    }
    // The request calls and poll(), which alone writes to the lock, come through here first. So a command
    // that waits in an old session cannot move the lock in a later one, which may only ask for the status.
    if (sessionOver.exchange(false)) {
        if (state.connectionState == SCANNING)
            transport.stopScan();
        else if (state.connectionState >= CONNECTING)
            transport.closeAtSessionEnd();
        resetConnection();
    }
}

void eQ3::resetConnection() {
    scanning = false;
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
    if (mutex.take(0)) {
        applyBleEvents();
        if (state.connectionState == SCANNING && scanEnded) {
            Log::warning("BLE", "lock_not_found", {{"other_devices", otherDevicesInScan.load()}});
            startScan();
        } else if (state.connectionState == FOUND) {
            Log::debug("BLE", "connecting", {{"address", address}});
            transport.connect(address);
        } else if (state.connectionState == CONNECTING) {
            Log::debug("BLE", "opening_channel");
            if (transport.openLockChannel()) {
                Log::info("BLE", "lock_connected");
                lastActivity = nowSeconds();
                state.connectionState = CONNECTED;
                auto queueFunc = queue.find(CONNECTED);
                if (queueFunc != queue.end()) {
                    auto pendingStep = std::move(queueFunc->second);
                    queue.erase(queueFunc);
                    pendingStep();
                }
            } else {
                Log::warning("BLE", "channel_open_failed");
                resetConnection();
                transport.disconnect();
            }
        } else {
            sendPendingAcks();
            sendNextFragment();
            lastActivity = nowSeconds();
        }
        // TODO disconnect if no answer for long time?
        mutex.give();
    }
    return true;
}

// -----------------------------------------------------------------------------
// --[onDeviceFound]------------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::onDeviceFound(const std::string &foundAddress, int rssi) {
    // Advertisements that arrive after the scan was stopped or the session ended are stale.
    // The scan stops here, as soon as the lock is heard; poll() takes it from there.
    if (foundAddress == address && scanning.exchange(false)) {
        Log::info("BLE", "lock_found", {{"address", foundAddress}, {"rssi", rssi}});
        lockRssi = rssi;
        transport.stopScan();
        lockSeen = true;
    }
}

// -----------------------------------------------------------------------------
// --[onScanComplete]----------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::onScanComplete(int devicesSeen) {
    if (!scanning)
        return; // the lock was found (or the session ended) - nothing is missed
    otherDevicesInScan = devicesSeen;
    scanEnded = true;
}

// -----------------------------------------------------------------------------
// --[setOnStatusChange]--------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::setOnStatusChange(std::function<void(LockStatus)> cb) {
    MutexLock lock(mutex, SEMAPHORE_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        logMutexTimeout("set_status_callback");
        return;
    }
    onStatusChange = cb;
}

// -----------------------------------------------------------------------------
// --[lock report]-------------------------------------------------------------
// -----------------------------------------------------------------------------
LockReport eQ3::report() {
    MutexLock lock(mutex, REPORT_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        LockReport noNews;
        noNews.status = LOCK_STATUS_AWAITING_ANSWER;
        return noNews;
    }
    return lastReport;
}

void eQ3::markAwaitingAnswer() {
    MutexLock lock(mutex, SEMAPHORE_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        logMutexTimeout("mark_awaiting_answer");
        return;
    }
    lastReport.status = LOCK_STATUS_AWAITING_ANSWER;
    lastReport.rssiMeasured = false;
    lastReport.rawData.clear();
}

LockReport eQ3::markAnswerTimedOut(LockReport inHand) {
    MutexLock lock(mutex, SEMAPHORE_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        logMutexTimeout("mark_timed_out");
        inHand.status = LOCK_STATUS_TIMED_OUT;
        return inHand;
    }
    if (lastReport.status == LOCK_STATUS_AWAITING_ANSWER)
        lastReport.status = LOCK_STATUS_TIMED_OUT;
    return lastReport;
}

// -----------------------------------------------------------------------------
// --[exchangeNonces]-----------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::exchangeNonces() {
    state.local_session_nonce.clear();
    for (int i = 0; i < 8; i++)
        state.local_session_nonce.append(1, random());
    auto msg = std::make_shared<eQ3Message::Connection_Request_Message>();
    Log::debug("Lock", "nonce_exchange_started");
    sendMessage(msg);
}

// -----------------------------------------------------------------------------
// --[connect]------------------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::connect() {
    state.connectionState = SCANNING;
    // Logged first: a stack that refuses the scan logs an error, which must come after this.
    Log::info("BLE", "scan_started", {{"address", address}});
    startScan();
}

void eQ3::startScan() {
    scanEnded = false;
    scanning = true;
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
    sessionOver = true;
    MutexLock lock(mutex, SEMAPHORE_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        logMutexTimeout("end_session");
        return;
    }
    applyBleEvents();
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
                Log::debug("Lock", "queued_request_resumed");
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
        frag.awaitedType = (i == chunks - 1) ? msg->answerType() : eQ3Message::FRAGMENT_ACK;
        frag.data.append(data.substr(i * 15, 15));
        if (frag.data.length() < 16)
            frag.data.append(16 - (frag.data.length() % 16), 0);  // padding
        sendQueue.push(frag);
    }
    Log::debug("Lock", "request_queued", {{"type", static_cast<uint8_t>(msg->id)}, {"fragments", chunks}});
    return true;
}

// -----------------------------------------------------------------------------
// --[onNotify]-----------------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::onNotify(const std::string &data) {
    MutexLock lock(mutex, SEMAPHORE_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        logMutexTimeout("notification");
        return;
    }
    eQ3Message::MessageFragment frag;
    lastActivity = nowSeconds();
    frag.data = data;
    recvFragments.push_back(frag);
    Log::trace("Lock", "fragment_received", {{"data", string_to_hex(frag.data)}});
    if (frag.isLast()) {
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
                Log::trace("Lock", "security_counter",
                           {{"received", msg_security_counter}, {"last", state.remote_security_counter}});
                Log::warning("Lock", "message_rejected", {{"reason", "wrong_security_counter"}});
                return;
            }
            state.remote_security_counter = msg_security_counter;
            string msg_auth_value = msgdata.substr(msgdata.length() - 4, 4);
            std::string decrypted = crypt_data(msgdata.substr(1, msgdata.length() - 7), msgtype, state.local_session_nonce, state.remote_security_counter, state.user_key);
            Log::trace("Lock", "encrypted_message",
                       {{"auth_value", string_to_hex(msg_auth_value)},
                        {"data", string_to_hex(msgdata.substr(1, msgdata.length() - 7))}});
            std::string computed_auth_value = compute_auth_value(decrypted, msgtype, state.local_session_nonce, state.remote_security_counter, state.user_key);
            if (msg_auth_value != computed_auth_value) {
                Log::error("Lock", "message_rejected", {{"reason", "wrong_auth_value"}});
                return;
            }
            msgdata = decrypted;
            Log::trace("Lock", "decrypted_message", {{"data", string_to_hex(msgdata)}});
        }

        releaseAnsweredFragment(msgtype, msgdata);

        switch (msgtype) {
            case eQ3Message::FRAGMENT_ACK: // the fragment it acknowledges was released above
                return;

            case 0x81: // answer with security
                // TODO call callback to user that pairing succeeded
                Log::debug("Lock", "answer_with_security");
                break;

            case 0x01: // answer without security
                // TODO report error
                Log::warning("Lock", "answer_without_security");
                break;

            case 0x05: {
                // status changed notification
                Log::info("Lock", "status_changed");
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

                Log::debug("Lock", "nonces_exchanged");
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
                Log::info("Lock", "state_received",
                          {{"state", lockStatusName(message.getLockStatus())}, {"code", message.getLockStatus()}});
                lastReport.status = message.getLockStatus();
                lastReport.rawData = message.data;
                //onStatusChange((LockStatus)message.getLockStatus()); // BUG: löst einen Reset aus!!
                break;
            }

            default:
            /*case 0x8f: */{ // user info
                Log::debug("Lock", "message_ignored", {{"type", static_cast<uint8_t>(msgtype)}});
                return;
            }
        }

    } else {
        // create ack
        Log::debug("Lock", "fragment_ack_queued");
        ackQueue.push(eQ3Message::FragmentAckMessage(frag.getStatusByte()));
    }
}

// A queued fragment leaves the queue only when the lock sends what it waits for: the ack of
// exactly that fragment, or the answer to its request. Other messages, such as the unsolicited
// status change, are events and leave it queued (to be written again if the answer got lost).
// The caller holds the mutex.
void eQ3::releaseAnsweredFragment(char receivedType, const std::string &receivedData) {
    if (sendQueue.empty() || sendQueue.front().awaitedType != receivedType)
        return;
    bool isAckOfOtherFragment = receivedType == eQ3Message::FRAGMENT_ACK && receivedData[1] != sendQueue.front().data[0];
    if (!isAckOfOtherFragment)
        sendQueue.pop();
}

// -----------------------------------------------------------------------------
// --[pairingRequest]-----------------------------------------------------------
// -----------------------------------------------------------------------------
void eQ3::pairingRequest(std::string cardkey) {
    MutexLock lock(mutex, SEMAPHORE_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        logMutexTimeout("pairing_request");
        return;
    }
    applyBleEvents();
    sendPairingRequest(cardkey);
}

// The caller holds the mutex.
void eQ3::sendPairingRequest(const std::string &cardkey) {
    if (state.connectionState < NONCES_EXCHANGED) {
        // TODO check if slot for nonces_exchanged is already set?

        // TODO callback when pairing finished, or make blocking?
        queue.insert(make_pair(NONCES_EXCHANGED,[this,cardkey]{
            sendPairingRequest(cardkey);
        }));
        Log::info("Lock", "pairing_started");
        exchangeNonces();
        return;
    }
    auto message = std::make_shared<eQ3Message::PairingRequestMessage>();
    //return concatenated_array([data.user_id], padded_array(data.encrypted_pair_key, 22, 0), integer_to_byte_array(data.security_counter, 2), data.authentication_value);
    message->data.append(1, state.user_id);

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
    // The session can end while poll() writes an acknowledgement. What waits here belongs to that session.
    if (sessionOver || sendQueue.empty())
        return;
    // A fragment the lock has not answered within RESEND_AFTER_SECONDS is written again.
    // Resends are not capped: the bridge gives up on a request after its own timeout, and a
    // disconnect clears the send queue, so a lock that stays silent cannot keep this running.
    if (sendQueue.front().sent && nowSeconds() - sendQueue.front().timeSent < RESEND_AFTER_SECONDS)
        return;
    sendQueue.front().sent = true;
    string data = sendQueue.front().data;
    sendQueue.front().timeSent = nowSeconds();
    Log::trace("Lock", "fragment_sent", {{"data", string_to_hex(data)}});
    assert(data.length() == 16);
    transport.write(data);
}

void eQ3::sendPendingAcks() {
    while (!ackQueue.empty()) {
        Log::trace("Lock", "fragment_ack_sent", {{"data", string_to_hex(ackQueue.front().data)}});
        transport.write(ackQueue.front().data);
        ackQueue.pop();
    }
}

void eQ3::sendCommand(CommandType command) {
    MutexLock lock(mutex, SEMAPHORE_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        logMutexTimeout("command");
        return;
    }
    applyBleEvents();
    auto msg = std::make_shared<eQ3Message::CommandMessage>(command);
    sendMessage(msg);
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
    MutexLock lock(mutex, SEMAPHORE_WAIT_TIME_MS);
    if (!lock.isHeld()) {
        logMutexTimeout("status_request");
        return;
    }
    applyBleEvents();
    auto message = std::make_shared<eQ3Message::StatusRequestMessage>();
    sendMessage(message);
}
