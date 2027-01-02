#include "Bridge.h"
#include "Log.h"
#include "eQ3_util.h"

namespace {
const std::string MQTT_SUB = "/command";
const std::string MQTT_PUB = "/state";
const std::string MQTT_PUB2 = "/task";
const std::string MQTT_PUB3 = "/battery";
const uint8_t BATTERY_LOW_FLAG = 0x80;
const std::string MQTT_PUB4 = "/rssi";
const std::string MQTT_LOCK_STATE = "/lock_state";
const std::string MQTT_AVAILABILITY = "/availability";
const std::string ONLINE = "online";
const std::string OFFLINE = "offline"; // the broker publishes it when the connection breaks

// The first character of an MQTT command payload.
const char COMMAND_STATUS = '1';
const char COMMAND_UNLOCK = '2';
const char COMMAND_LOCK = '3';
const char COMMAND_OPEN = '4';
const char COMMAND_TOGGLE = '5';
const char COMMAND_PAIR = '6';

// Published to the command topic before a command runs. It tells other clients that the command was
// taken. It is not retained, so it does not clear a command that the broker keeps.
const std::string COMMAND_RESET = "0";

// A command that moves the lock and waited longer than this is dropped.
const uint32_t COMMAND_MAX_AGE_MS = 60000;
// Behind a session without an answer nothing may run: a toggle there would start from the wrong state.
static_assert(COMMAND_MAX_AGE_MS < LOCK_TIMEOUT * 2000 + 1000, "a waiting command must not outlive a lock timeout");

// After a session without a clear answer the status is asked for again, this many times and this far apart.
const int STATUS_RETRIES = 2;
const uint32_t STATUS_RETRY_WAIT_MS = 5 * 60 * 1000UL;

const size_t CARD_KEY_LENGTH = 56;

// The waits below must stay well under the 20 s task watchdog period (WDT_TIMEOUT in src/main.cpp).
const uint32_t WIFI_CHECK_INTERVAL_MS = 500;
const int WIFI_MAX_CHECKS = 100;
const uint32_t WIFI_LOG_INTERVAL_MS = 5000;

// MQTT reconnect policy: retry with a doubling backoff, and restart the board as a last resort.
const uint32_t MQTT_RETRY_INITIAL_MS = 5000;
const uint32_t MQTT_RETRY_MAX_MS = 60000;
const uint32_t MQTT_WAIT_SLICE_MS = 5000; // feeds the watchdog and checks WiFi this often
const uint32_t MQTT_LAST_RESORT_RESTART_MS = 30 * 60 * 1000UL;

const uint32_t LOG_DELIVERY_INTERVAL_MS = 1000; // while idle
const uint32_t LOG_ADDRESS_WAIT_MS = 2000;      // at boot, for the log server's address
const uint32_t LOG_ADDRESS_CHECK_INTERVAL_MS = 100;
const int MQTT_READS_PER_PASS = 20; // packets; bounds one pass under a busy command topic

// A BLE link closes within the supervision timeout (4 s) when the lock is out of reach.
const uint32_t BLE_LINK_CLOSE_TIMEOUT_MS = 6000;
const uint32_t BLE_LINK_CHECK_INTERVAL_MS = 100;

// PubSubClient::state() codes, as log values.
const char *mqttFailureReason(int state) {
    switch (state) {
    case -4:
        return "connection_timeout";
    case -3:
        return "connection_lost";
    case -2:
        return "network_or_tls_failure";
    case -1:
        return "disconnected";
    case 1:
        return "bad_protocol";
    case 2:
        return "bad_client_id";
    case 3:
        return "broker_unavailable";
    case 4:
        return "bad_credentials";
    case 5:
        return "unauthorized";
    default:
        return "unknown";
    }
}

// The TLS code belongs to this attempt only after a network or TLS failure (state -2), and
// only when negative; -1 means the connection was not opened. The code is logged with its
// text, which says nothing for network errors.
void logBrokerFailure(int state, const TlsError &tls) {
    if (state == -2 && tls.code < 0 && tls.code != -1)
        Log::warning("MQTT", "connect_failed",
                     {{"reason", mqttFailureReason(state)}, {"rc", state}, {"tls_error", tls.code}, {"cause", tls.text}});
    else
        Log::warning("MQTT", "connect_failed", {{"reason", mqttFailureReason(state)}, {"rc", state}});
}

void logPublish(const std::string &topic, const std::string &message, bool accepted) {
    if (accepted)
        Log::debug("MQTT", "published", {{"topic", topic}, {"value", message}});
    else
        Log::warning("MQTT", "publish_failed", {{"topic", topic}, {"value", message}});
}

// The name of a command, or nullptr for any other character.
const char *commandName(char command) {
    switch (command) {
    case COMMAND_STATUS:
        return "status";
    case COMMAND_UNLOCK:
        return "unlock";
    case COMMAND_LOCK:
        return "lock";
    case COMMAND_OPEN:
        return "open";
    case COMMAND_TOGGLE:
        return "toggle";
    case COMMAND_PAIR:
        return "pair";
    default:
        return nullptr;
    }
}

bool movesTheLock(char command) {
    return command == COMMAND_UNLOCK || command == COMMAND_LOCK || command == COMMAND_OPEN || command == COMMAND_TOGGLE;
}

// The word for a movement while it runs, or nullptr for a command that moves nothing.
const char *progressWord(char command) {
    switch (command) {
    case COMMAND_UNLOCK:
        return "unlocking";
    case COMMAND_LOCK:
        return "locking";
    case COMMAND_OPEN:
        return "opening";
    default:
        return nullptr;
    }
}

bool isKnownLockState(int status) {
    return status == 2 || status == 3 || status == 4; // unlocked, locked, open
}

// Anything else is no clear answer.
const char *clearLockStateName(int status) {
    return lockStatusName(isKnownLockState(status) ? status : UNKNOWN);
}
} // namespace

Bridge::Bridge(BridgeConfig config, WifiConnection &wifi, MqttConnection &mqtt, BleRadio &bleRadio,
               Board &board, Clock &clock, eQ3 &keyble, LogDelivery &logDelivery)
    : config(config), wifi(wifi), mqtt(mqtt), bleRadio(bleRadio), board(board), clock(clock), keyble(keyble),
      logDelivery(logDelivery) {}

// A wait that keeps the task watchdog fed, so only a stuck bridge trips it.
void Bridge::pause(uint32_t ms) {
    clock.delay(ms);
    board.feedWatchdog();
}

// Waits for the BLE link to close, with the watchdog fed. False when it is still up after the timeout.
bool Bridge::waitForBleLinkToClose() {
    for (uint32_t waited = 0; bleRadio.linkIsUp(); waited += BLE_LINK_CHECK_INTERVAL_MS) {
        if (waited >= BLE_LINK_CLOSE_TIMEOUT_MS)
            return false;
        pause(BLE_LINK_CHECK_INTERVAL_MS);
    }
    return true;
}

// Reads all commands that wait in the connection. What is unread when WiFi goes off is lost: the broker
// does not send it again.
void Bridge::readArrivedCommands() {
    for (int reads = 0; reads < MQTT_READS_PER_PASS && mqtt.hasUnreadData(); reads++)
        mqtt.loop();
}

// A command can wait unread in the connection. True when one waits, or when there is still more to
// read than one pass takes.
bool Bridge::commandMayWait() {
    for (int reads = 0; reads < MQTT_READS_PER_PASS && pendingCommands.empty() && mqtt.hasUnreadData(); reads++)
        mqtt.loop();
    return !pendingCommands.empty() || mqtt.hasUnreadData();
}

// The boot lines should go out before the first lock session, so the log server's address is
// worth a short wait. A command from the owner ends it. False when the address is still not known.
bool Bridge::waitForLogServerAddress() {
    const uint32_t startedAt = clock.millis();
    while (logDelivery.waitsForAddress()) {
        if (commandMayWait() || clock.millis() - startedAt >= LOG_ADDRESS_WAIT_MS)
            return false;
        pause(LOG_ADDRESS_CHECK_INTERVAL_MS);
    }
    return true;
}

// A command from the owner comes first: a delivery can take up to 2 seconds.
void Bridge::deliverLogIfNoCommandWaits() {
    if (commandMayWait())
        return;
    board.feedWatchdog();
    logDelivery.deliver();
    board.feedWatchdog();
}

// Every deliberate restart says why first.
void Bridge::restartBoard(const char *reason) {
    Log::error("Boot", "restart", {{"reason", reason}});
    board.restart();
}

// ---[LED Stuff]------------------------------------------------------------
void Bridge::allLedsOff() {
    board.setLeds(false, false);
}

void Bridge::redLedOn(int duration) {
    board.setLeds(true, false);
    if (duration > 0) {
        clock.delay(duration);
        allLedsOff();
    }
}

void Bridge::greenLedOn(int duration) {
    board.setLeds(false, true);
    if (duration > 0) {
        clock.delay(duration);
        allLedsOff();
    }
}

// ---[MqttCallback]------------------------------------------------------------
void Bridge::onMqttMessage(const std::string &payload, bool kept) {
    if (payload.empty()) { // clears the command that the broker kept
        Log::debug("Command", "command_topic_cleared");
        return;
    }
    const char command = payload[0];
    const char *name = commandName(command);
    if (name && kept) {
        ignoreKeptCommand(name);
    } else if (name) {
        Log::info("Command", "command_received", {{"command", name}});
        enqueueCommand(command);
    } else if (payload == COMMAND_RESET) {
        Log::debug("Command", "command_reset_seen");
    } else {
        // Never the payload itself: a key or password can be sent here by mistake.
        Log::warning("Command", "command_unknown", {{"length", payload.size()}});
    }
}

// Nobody knows how old a command is that the broker kept. It may even have run already: the broker
// passes a retained command on without the flag while the bridge is subscribed, and keeps a copy.
// Only its flag counts, so it stays ignored when the clear gets lost.
void Bridge::ignoreKeptCommand(const char *name) {
    Log::warning("Command", "kept_command_ignored", {{"command", name}});
    const std::string topic = config.mqttTopic + MQTT_SUB;
    if (!mqtt.clearRetained(topic))
        Log::warning("MQTT", "clear_failed", {{"topic", topic}});
}

// Commands wait in arrival order and run one per BLE session (see startNextSession).
// A command identical to the newest waiting one is coalesced into it: a repeated
// lock, unlock, open, status or pair has nothing new to say.
// Two toggles cancel each other out. That happens here, before the first one runs: otherwise the
// second could expire after it, and the door would stay where nobody wanted it. A status request
// takes their place, so that the owner still gets an answer.
void Bridge::enqueueCommand(char command) {
    const uint32_t now = clock.millis();
    if (command != COMMAND_TOGGLE && !pendingCommands.empty() && pendingCommands.back().command == command) {
        pendingCommands.back().receivedAt = now;
        Log::info("Command", "command_merged", {{"command", commandName(command)}});
        return;
    }
    if (command == COMMAND_TOGGLE) {
        auto newest = pendingCommands.rbegin();
        while (newest != pendingCommands.rend() && !movesTheLock(newest->command))
            ++newest;
        if (newest != pendingCommands.rend() && newest->command == COMMAND_TOGGLE) {
            if (&*newest == &pendingCommands.front())
                toggleAskedForStatus = false;
            *newest = {COMMAND_STATUS, now};
            Log::info("Command", "toggles_cancelled");
            return;
        }
    }
    pendingCommands.push_back({command, now});
}

void Bridge::logDropped(const PendingCommand &dropped, const char *reason) {
    Log::warning("Command", "command_dropped",
                 {{"command", commandName(dropped.command)},
                  {"reason", reason},
                  {"age_s", (clock.millis() - dropped.receivedAt) / 1000}});
}

// The owner no longer expects the door to move. A toggle right behind a dropped command goes too: it
// was meant for the state which that command would have left.
bool Bridge::dropNextCommandWhenTooOld() {
    const PendingCommand next = pendingCommands.front();
    if (!movesTheLock(next.command) || clock.millis() - next.receivedAt <= COMMAND_MAX_AGE_MS)
        return false;
    logDropped(next, "too_old");
    pendingCommands.pop_front();
    toggleAskedForStatus = false;
    for (auto it = pendingCommands.begin(); it != pendingCommands.end(); ++it) {
        if (!movesTheLock(it->command))
            continue;
        if (it->command == COMMAND_TOGGLE) {
            logDropped(*it, "followed_a_dropped_command");
            pendingCommands.erase(it);
        }
        break;
    }
    return true;
}

// ---[MQTTpublish]-------------------------------------------------------------
bool Bridge::publish(const std::string &topicSuffix, const std::string &message) {
    const std::string topic = config.mqttTopic + topicSuffix;
    return reportPublish(topic, message, mqtt.publish(topic, message));
}

bool Bridge::publishRetained(const std::string &topicSuffix, const std::string &message) {
    const std::string topic = config.mqttTopic + topicSuffix;
    return reportPublish(topic, message, mqtt.publishRetained(topic, message));
}

bool Bridge::reportPublish(const std::string &topic, const std::string &message, bool accepted) {
    logPublish(topic, message, accepted);
    greenLedOn(300);
    return accepted;
}

void Bridge::publishProgress(char command) {
    const char *progress = progressWord(command);
    if (!progress)
        return;
    // Without the LED, which takes time: a command that arrives in it would be lost.
    const std::string topic = config.mqttTopic + MQTT_LOCK_STATE;
    logPublish(topic, progress, mqtt.publishRetained(topic, progress));
}

void Bridge::publishState() {
    reconnectExpected = false;
    const LockReport &report = finishedReport;
    status = report.status;
    bool accepted = publishRetained(MQTT_PUB, lockStatusName(status));
    accepted &= publishRetained(MQTT_LOCK_STATE, clearLockStateName(status));

    clock.delay(100);

    accepted &= publishRetained(MQTT_PUB2, "waiting");

    const char *battery = "unknown";
    // Only bit 7 of status byte 1 is the battery flag; the lock sets other bits too (e.g. 0x11).
    if (report.rawData.size() > 1) {
        bool batteryLow = (static_cast<uint8_t>(report.rawData[1]) & BATTERY_LOW_FLAG) != 0;
        accepted &= publishRetained(MQTT_PUB3, batteryLow ? "false" : "true");
        battery = batteryLow ? "low" : "good";
    }

    std::string rssi = "unknown";
    if (report.rssiMeasured) {
        rssi = Log::decimal(report.rssi);
        accepted &= publishRetained(MQTT_PUB4, rssi);
    }
    // A result that a live connection refused is dropped, so that it never blocks the next command.
    statusUpdated = !accepted && !mqtt.connected();
    if (statusUpdated)
        return;
    if (accepted)
        Log::info("MQTT", "result_published",
                  {{"state", lockStatusName(status)}, {"battery", battery}, {"rssi", rssi}});
    Log::debug("Command", "waiting_for_command");
}

// ---[MQTT-Setup]--------------------------------------------------------------
// Waits in slices that keep the watchdog fed. Returns false as soon as WiFi is gone.
bool Bridge::waitWhileWifiIsUp(uint32_t ms) {
    while (ms > 0) {
        uint32_t slice = ms < MQTT_WAIT_SLICE_MS ? ms : MQTT_WAIT_SLICE_MS;
        // The delivery takes its time out of the slice, so the retries stay as far apart.
        const uint32_t sliceStart = clock.millis();
        deliverLogIfNoCommandWaits();
        const uint32_t spent = clock.millis() - sliceStart;
        pause(spent < slice ? slice - spent : 0);
        ms -= slice;
        if (!wifi.isConnected())
            return false;
    }
    return true;
}

// Connects to the broker, retrying with a growing backoff. Returns false when WiFi was lost
// meanwhile: the caller then has to rejoin WiFi first. Restarts the board when the broker
// stays unreachable for MQTT_LAST_RESORT_RESTART_MS although WiFi is up.
bool Bridge::setupMqtt() {
    uint32_t retryDelay = MQTT_RETRY_INITIAL_MS;
    uint32_t firstFailureAt = 0;
    bool failedBefore = false;
    while (!mqtt.connected()) { // Loop until we're reconnected to the MQTT server
        if (!wifi.isConnected()) {
            Log::warning("MQTT", "connect_aborted", {{"reason", "wifi_lost"}});
            return false;
        }
        Log::debug("MQTT", "connecting");
        if (mqtt.connect({config.mqttTopic + MQTT_AVAILABILITY, OFFLINE})) {
            Log::info("MQTT", "connected");
            std::string topic = config.mqttTopic + MQTT_SUB;
            if (mqtt.subscribe(topic)) {
                Log::debug("MQTT", "subscribe_sent", {{"topic", topic}}); // the client ignores the acknowledgement
                publishRetained(MQTT_AVAILABILITY, ONLINE);
            } else {
                Log::error("MQTT", "subscribe_failed", {{"topic", topic}});
            }
            publishAnnouncements();
            return true;
        }

        logBrokerFailure(mqtt.state(), mqtt.lastTlsError());
        if (!failedBefore) {
            failedBefore = true;
            firstFailureAt = clock.millis();
        }
        if (clock.millis() - firstFailureAt >= MQTT_LAST_RESORT_RESTART_MS) {
            restartBoard("mqtt_connect_failed");
        }
        Log::debug("MQTT", "retry_scheduled", {{"delay_s", retryDelay / 1000}});
        if (!waitWhileWifiIsUp(retryDelay)) {
            Log::warning("MQTT", "connect_aborted", {{"reason", "wifi_lost"}});
            return false;
        }
        retryDelay = retryDelay * 2 > MQTT_RETRY_MAX_MS ? MQTT_RETRY_MAX_MS : retryDelay * 2;
    }
    return true;
}

// They can be long, so the log shows their size instead of the text.
void Bridge::publishAnnouncements() {
    for (const RetainedMessage &announcement : config.announcements) {
        const bool accepted = mqtt.publishRetained(announcement.topic, announcement.message);
        if (accepted)
            Log::debug("MQTT", "published", {{"topic", announcement.topic}, {"size", announcement.message.size()}});
        else
            Log::warning("MQTT", "publish_failed",
                         {{"topic", announcement.topic}, {"size", announcement.message.size()}});
    }
}

// ---[Wifi Signalquality]-----------------------------------------------------
int Bridge::wifiSignalQuality() {
    float signal = 2 * (wifi.rssi() + 100);
    if (signal > 100)
        return 100;
    return signal;
}

// ---[SetWifi]-----------------------------------------------------------------
void Bridge::setWifi(bool active) {
    wifiActive = active;
    wifi.setEnabled(active);
    Log::debug("WiFi", active ? "radio_on" : "radio_off");
}

// ---[SetupWiFi]---------------------------------------------------------------
void Bridge::setupWifi() {
    wifi.begin();
    for (int checks = 0; !wifi.isConnected(); checks++) {
        const uint32_t waitedMs = checks * WIFI_CHECK_INTERVAL_MS;
        if (waitedMs % WIFI_LOG_INTERVAL_MS == 0)
            Log::debug("WiFi", "join_pending", {{"waited_s", waitedMs / 1000}});
        pause(WIFI_CHECK_INTERVAL_MS);

        if (checks >= WIFI_MAX_CHECKS)
            restartBoard("wifi_join_failed");
    }
    Log::info("WiFi", "joined",
              {{"ssid", wifi.ssid()}, {"ip", wifi.localIp()}, {"rssi", wifi.rssi()}, {"quality_pct", wifiSignalQuality()}});
    logDelivery.networkJoined();
}

// ---[Setup]-------------------------------------------------------------------
void Bridge::begin() {
    const ResetReason reset = board.resetReason();
    auto *logStart = reset.isFault ? Log::warning : Log::info;
    logStart("Boot", "started", {{"reset_reason", reset.name}});
    do {
        setupWifi();
    } while (!setupMqtt());

    greenLedOn(500);
    if (waitForLogServerAddress())
        deliverLogIfNoCommandWaits();

    // A command that arrived during the wait or the delivery runs before the status request.
    readArrivedCommands();
    // get lockstatus on boot
    enqueueCommand(COMMAND_STATUS);
}

// ---[loop]--------------------------------------------------------------------
void Bridge::loop() {
    // Wifi reconnect
    if (wifiActive) {
        if (!wifi.isConnected()) {
            if (reconnectExpected)
                Log::debug("WiFi", "rejoining");
            else
                Log::warning("WiFi", "connection_lost");
            setupWifi();
            redLedOn(0);
        } else {
            // MQTT connected?
            if (!mqtt.connected()) {
                redLedOn(0);
                if (wifi.isConnected()) {
                    if (reconnectExpected)
                        Log::debug("MQTT", "reconnecting");
                    else
                        Log::warning("MQTT", "connection_lost");
                    if (setupMqtt()) {
                        greenLedOn(500);
                        if (statusUpdated) {
                            publishState();
                            restartWhenBleStackIsUnusable();
                        }
                    }
                }
            } else {
                mqtt.loop();
            }
        }
    }
    // One BLE session per command or regular check, and only once the previous result is published.
    if (!waitForAnswer && !statusUpdated && (!pendingCommands.empty() || statusCheckIsDue())) {
        board.feedWatchdog(); // a packet that stalls can hold up each read for 15 s
        readArrivedCommands(); // safe even if the connection ends before the last read
        startNextSession();
    }

    if (waitForAnswer)
        finishCommandWhenAnswered();

    deliverLogWhenIdle();

    board.feedWatchdog();
}

// At most once a second, and only when no session runs and no result waits.
void Bridge::deliverLogWhenIdle() {
    const bool idle = wifiActive && mqtt.connected() && !waitForAnswer && !statusUpdated;
    if (!idle || clock.millis() - lastIdleDeliveryAt < LOG_DELIVERY_INTERVAL_MS)
        return;
    lastIdleDeliveryAt = clock.millis();
    deliverLogIfNoCommandWaits();
}

// The restart waits for the result of the session to be published, so it is not lost.
void Bridge::restartWhenBleStackIsUnusable() {
    if (!bleStackUnusable || statusUpdated)
        return;
    restartBoard("ble_link_stuck");
}

// A regular check notices a lock that was turned by hand. A retry is a check that comes sooner, because
// the last session of any kind gave no clear answer.
bool Bridge::statusCheckIsDue() {
    if (config.statusCheckIntervalMin == 0)
        return false;
    const uint32_t waitMs = statusRetriesLeft > 0 ? STATUS_RETRY_WAIT_MS : config.statusCheckIntervalMin * 60 * 1000;
    if (clock.millis() - lastSessionEndedAt < waitMs)
        return false;
    board.feedWatchdog(); // a packet that stalls can hold up each read for 15 s
    return !commandMayWait() && mqtt.connected(); // in this order: a read can end the connection
}

// Runs the oldest waiting command, or else the regular check or a retry. These two are never in the queue:
// they are the status request of a session for which no command has arrived by the time WiFi goes off. So a
// retry cannot repeat the command that failed.
void Bridge::startNextSession() {
    // A toggle needs to know the lock state. If it is not known, a status session runs first
    // and the toggle follows right after it. If the lock still does not tell (it is moving or
    // out of reach), the toggle ends here: that status session already published the outcome.
    if (toggleAskedForStatus && !isKnownLockState(status)) {
        toggleAskedForStatus = false;
        pendingCommands.pop_front();
        Log::warning("Command", "toggle_dropped", {{"state", lockStatusName(status)}});
        return;
    }
    if (pendingCommands.empty())
        Log::info("Command", statusRetriesLeft > 0 ? "status_retry_due" : "status_check_due");
    else if (dropNextCommandWhenTooOld())
        return;

    publish(MQTT_SUB, COMMAND_RESET);

    Log::debug("BLE", "radio_on");
    bleRadio.powerOn();
    publishRetained(MQTT_PUB2, "working");
    pause(200);

    // Nothing may wait between the last read and WiFi off. The command stays in the queue until then, so
    // that a repeated "open" is merged with it and does not open the door again after the session, and
    // a second toggle can still cancel the first.
    readArrivedCommands();
    // Only now is it certain what runs, and so whether a toggle needs the state first.
    const bool isCheck = pendingCommands.empty();
    toggleAskedForStatus = !isCheck && pendingCommands.front().command == COMMAND_TOGGLE && !isKnownLockState(status);
    const char command = isCheck || toggleAskedForStatus ? COMMAND_STATUS : pendingCommands.front().command;
    const char action = command == COMMAND_TOGGLE ? (status == LOCKED ? COMMAND_UNLOCK : COMMAND_LOCK) : command;
    // For the case that this session gets no clear answer. A failed retry starts no new series.
    statusRetriesLeft = isCheck && statusRetriesLeft > 0 ? statusRetriesLeft - 1 : STATUS_RETRIES;
    publishProgress(action);
    mqtt.disconnect(); // a session is no failure, so the broker must not publish the last will
    setWifi(false);
    if (toggleAskedForStatus) // the toggle stays in the queue and still has to run
        Log::info("Command", "toggle_needs_status", {{"state", lockStatusName(status)}});
    else if (!isCheck)
        pendingCommands.pop_front();

    redLedOn(0);
    board.yield();
    waitForAnswer = true;
    keyble.markAwaitingAnswer();
    starttime = clock.millis();

    Log::info("Command", "session_started", {{"command", commandName(command)}});
    if (action == COMMAND_OPEN) {
        keyble.open();
    } else if (action == COMMAND_LOCK) {
        keyble.lock();
    } else if (action == COMMAND_UNLOCK) {
        keyble.unlock();
    } else if (action == COMMAND_STATUS) {
        keyble.updateInfo();
    } else if (action == COMMAND_PAIR) {
        // Pairing is not implemented yet: only the key card data format is checked.
        Log::warning("Command", "pairing_not_supported");
        if (config.keyBleKeyCode.length() != CARD_KEY_LENGTH)
            Log::warning("Command", "card_key_invalid",
                         {{"length", config.keyBleKeyCode.length()},
                          {"expected_length", CARD_KEY_LENGTH},
                          {"expected_format", "M + 12 digit MAC + K + 32 digit card key + 10 digit serial"}});
    }
}

void Bridge::finishCommandWhenAnswered() {
    const uint32_t waitedMs = clock.millis() - starttime;
    bool timeout = (waitedMs > LOCK_TIMEOUT * 2000 + 1000);
    bool finished = false;

    LockReport report = keyble.report();
    int lockStatus = report.status;

    if ((lockStatus != LOCK_STATUS_AWAITING_ANSWER) || timeout) {
        if (lockStatus == MOVING) {
            // A status request for a toggle does not wait for the lock to stop moving:
            // the toggle is dropped and the user can try again.
            if (timeout || toggleAskedForStatus) {
                finished = true;
                if (timeout)
                    Log::warning("Lock", "moving_timeout", {{"waited_s", waitedMs / 1000}});
            }
        } else if (lockStatus == LOCK_STATUS_AWAITING_ANSWER) {
            if (timeout) {
                report = keyble.markAnswerTimedOut(report);
                finished = true;
                Log::error("Lock", "answer_timeout", {{"waited_s", waitedMs / 1000}});
            }
        } else {
            finished = true;
        }

        if (finished) {
            Log::info("Command", "session_finished",
                      {{"state", lockStatusName(report.status)}, {"duration_s", waitedMs / 1000}});
            finishedReport = report;
            // Also when the lock never answered: no disconnect event will arrive then.
            keyble.endSession();
            clock.delay(100);
            board.yield();

            // The BLE stack only cleans up after a link when it handles the disconnect event.
            // Powering it off before that leaves it unusable until the next boot. It is powered off
            // anyway, so it does not share the air and the RAM with WiFi, but then the board restarts.
            bool linkClosed = waitForBleLinkToClose();
            Log::debug("BLE", "radio_off");
            bleRadio.powerOff();
            clock.delay(2000);
            if (!linkClosed) {
                Log::error("BLE", "link_not_closed", {{"waited_ms", BLE_LINK_CLOSE_TIMEOUT_MS}});
                bleStackUnusable = true;
            }

            setWifi(true);

            greenLedOn(100);
            statusUpdated = true;
            reconnectExpected = true;
            waitForAnswer = false;
            lastSessionEndedAt = clock.millis();
            if (isKnownLockState(report.status))
                statusRetriesLeft = 0;
        }
    }
}
