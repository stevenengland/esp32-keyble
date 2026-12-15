#include "Bridge.h"
#include "Log.h"

namespace {
const std::string MQTT_SUB = "/command";
const std::string MQTT_PUB = "/state";
const std::string MQTT_PUB2 = "/task";
const std::string MQTT_PUB3 = "/battery";
const std::string MQTT_PUB4 = "/rssi";

// The waits below must stay well under the 20 s task watchdog period (WDT_TIMEOUT in src/main.cpp).
const uint32_t WIFI_CHECK_INTERVAL_MS = 500;
const int WIFI_MAX_CHECKS = 100;
const uint32_t MQTT_RETRY_INTERVAL_MS = 5000;

std::string lockStatusName(int status) {
    if (status == 1)
        return "moving";
    if (status == 2)
        return "unlocked";
    if (status == 3)
        return "locked";
    if (status == 4)
        return "open";
    if (status == 9)
        return "timeout";
    return "unknown";
}
} // namespace

Bridge::Bridge(BridgeConfig config, WifiConnection &wifi, MqttConnection &mqtt, BleRadio &bleRadio,
               Board &board, Clock &clock, eQ3 &keyble)
    : config(config), wifi(wifi), mqtt(mqtt), bleRadio(bleRadio), board(board), clock(clock), keyble(keyble) {}

// A wait that keeps the task watchdog fed, so only a stuck bridge trips it.
void Bridge::pause(uint32_t ms) {
    clock.delay(ms);
    board.feedWatchdog();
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
void Bridge::onMqttMessage(const std::string &payload) {
    Log::print("# MQTT: Message received: ");
    const char command = payload[0];
    std::string received;
    if (command == '6') {
        do_pair = true;
        received = "*** pair ***";
    } else if (command == '5') {
        do_toggle = true;
        received = "*** toggle ***";
    } else if (command == '4') {
        do_open = true;
        received = "*** open ***";
    } else if (command == '3') {
        do_lock = true;
        received = "*** lock ***";
    } else if (command == '2') {
        do_unlock = true;
        received = "*** unlock ***";
    } else if (command == '1') {
        do_status = true;
        received = "*** status ***";
    } else {
        return;
    }
    Log::line(received);
}

// ---[MQTTpublish]-------------------------------------------------------------
void Bridge::publish(const std::string &topicSuffix, const std::string &message) {
    std::string topic = config.mqttTopic + topicSuffix;
    mqtt.publish(topic, message);
    Log::line("# MQTT: published " + topic + "/" + message);
    greenLedOn(300);
}

void Bridge::publishState() {
    statusUpdated = false;
    status = keyble._LockStatus;
    publish(MQTT_PUB, lockStatusName(status));

    clock.delay(100);

    publish(MQTT_PUB2, "waiting");

    if (keyble.raw_data.size() > 1 && keyble.raw_data[1] == 0x81)
        publish(MQTT_PUB3, "false");
    if (keyble.raw_data.size() > 1 && keyble.raw_data[1] == 0x01)
        publish(MQTT_PUB3, "true");

    publish(MQTT_PUB4, Log::decimal(keyble._RSSI));
    Log::line("# MQTT: waiting for command...");
}

// ---[MQTT-Setup]--------------------------------------------------------------
void Bridge::setupMqtt() {
    while (!mqtt.connected()) { // Loop until we're reconnected to the MQTT server
        Log::line("# MQTT: Connect to MQTT-Broker... ");
        if (mqtt.connect()) {
            Log::line("# MQTT: Connected!");
            std::string topic = config.mqttTopic + MQTT_SUB;
            mqtt.subscribe(topic);
            Log::line("# MQTT: Subscribed to topic: " + topic);
        } else {
            Log::line("# MQTT: !!! error, rc=" + Log::decimal(mqtt.state()));
            pause(MQTT_RETRY_INTERVAL_MS);
        }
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
    Log::line(active ? "# WiFi: Enabled" : "# WiFi: Disabled");
}

// ---[SetupWiFi]---------------------------------------------------------------
void Bridge::setupWifi() {
    wifi.begin();
    if (wifi.isConnected()) {
        Log::line("# WiFi: Connected to SSiD: " + wifi.ssid());
    }
    int maxWait = WIFI_MAX_CHECKS;
    while (!wifi.isConnected()) {
        Log::line("# WiFi: Checking SSiD: " + wifi.ssid());
        pause(WIFI_CHECK_INTERVAL_MS);

        if (maxWait <= 0)
            board.restart();
        maxWait--;
    }
    Log::line("# WiFi: Connected!");
    Log::line("# WiFi: Signalquality: " + Log::decimal(wifiSignalQuality()) + "% - RSSI = " + Log::decimal(wifi.rssi()));
    Log::line("# WiFi: Connected to IP: " + wifi.localIp());
}

// ---[Setup]-------------------------------------------------------------------
void Bridge::begin() {
    Log::line("---Starting up...---");
    Log::line("# Boot: Reset reason: " + board.resetReason());
    setupWifi();
    setupMqtt();

    greenLedOn(500);

    // get lockstatus on boot
    do_status = true;
}

// ---[loop]--------------------------------------------------------------------
void Bridge::loop() {
    // Wifi reconnect
    if (wifiActive) {
        if (!wifi.isConnected()) {
            Log::line("# WiFi: Disconnected, reconnect...");
            setupWifi();
            redLedOn(0);
        } else {
            // MQTT connected?
            if (!mqtt.connected()) {
                redLedOn(0);
                if (wifi.isConnected()) {
                    Log::line("# MQTT: Disconnected, reconnect...");
                    setupMqtt();
                    greenLedOn(500);
                    if (statusUpdated) {
                        publishState();
                    }
                }
            } else {
                mqtt.loop();
            }
        }
    }
    if (do_open || do_lock || do_unlock || do_status || do_toggle || do_pair)
        startPendingCommand();

    if (waitForAnswer)
        finishCommandWhenAnswered();

    board.feedWatchdog();
}

void Bridge::startPendingCommand() {
    // Avoid that a reboot at any time will repeat the last command if the message in the sub topic is not deleted
    Log::line("# MQTT: Reset /command before executing command.");
    publish(MQTT_SUB, "0");

    Log::line("# BLE: init BLE device");
    bleRadio.powerOn();
    publish(MQTT_PUB2, "working");
    clock.delay(200);
    setWifi(false);
    redLedOn(0);
    board.yield();
    waitForAnswer = true;
    keyble._LockStatus = -1;
    starttime = clock.millis();

    if (do_open) {
        Log::line("*** open ***");
        keyble.open();
        do_open = false;
    }

    if (do_lock) {
        Log::line("*** lock ***");
        keyble.lock();
        do_lock = false;
    }

    if (do_unlock) {
        Log::line("*** unlock ***");
        keyble.unlock();
        do_unlock = false;
    }

    if (do_status) {
        Log::line("*** get state ***");
        keyble.updateInfo();
        do_status = false;
    }

    if (do_toggle) {
        Log::line("*** toggle ***");
        if ((status == 2) || (status == 4)) {
            keyble.lock();
            do_lock = false;
        }
        if (status == 3) {
            keyble.unlock();
            do_unlock = false;
        }
        do_toggle = false;
    }

    if (do_pair) {
        Log::line("*** pair ***");
        // Pairing is not implemented yet: only the key card data format is checked.
        if (config.keyBleKeyCode.length() != 56) {
            Log::line("# invalid CardKey! Pattern example:");
            Log::line("  M followed by KeyBLE MAC length 12");
            Log::line("  K followed by KeyBLE CardKey length 32");
            Log::line("  Serialnumber");
            Log::line("  MxxxxxxxxxxxxKxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxSSSSSSSSSS");
        }
        do_pair = false;
    }
}

void Bridge::finishCommandWhenAnswered() {
    bool timeout = (clock.millis() - starttime > LOCK_TIMEOUT * 2000 + 1000);
    bool finished = false;

    if ((keyble._LockStatus != -1) || timeout) {
        if (keyble._LockStatus == 1) {
            if (timeout) {
                finished = true;
                Log::line("# BLE: !!! Lockstatus 1 - timeout !!!");
            }
        } else if (keyble._LockStatus == -1) {
            if (timeout) {
                keyble._LockStatus = 9; // timeout
                finished = true;
                Log::line("# BLE: !!! Lockstatus -1 - timeout !!!");
            }
        } else if (keyble._LockStatus != 1) {
            finished = true;
        }

        if (finished) {
            Log::line("# BLE: Done!");
            // Whatever the lock did not answer in time must not run on the next connection.
            keyble.abandonPendingCommands();
            do {
                keyble.disconnect();
                pause(100);
            } while (keyble.state.connectionState != DISCONNECTED && !timeout);

            clock.delay(100);
            board.yield();

            Log::line("# BLE: De-init BLE device");
            bleRadio.powerOff();
            clock.delay(2000);

            setWifi(true);

            greenLedOn(100);
            statusUpdated = true;
            waitForAnswer = false;
        }
    }
}
