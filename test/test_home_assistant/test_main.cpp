#include <ArduinoJson.h>
#include <cstdio>
#include <set>
#include <string>
#include <unity.h>
#include <vector>
#include "BridgeOnFakeBoard.h"
#include "HomeAssistant.h"
#include "HomeAssistantSettings.h"
#include "Log.h"
#include "LogCapture.h"

namespace {
const std::string DISCOVERY_TOPIC = "homeassistant/device/keyble_001a22aabbcc/config";
const uint8_t LOCK_COMMAND_MESSAGE = 0x87; // the type of a message that moves the lock

HomeAssistant::Settings defaultSettings() {
    return {true, "homeassistant", "eQ-3 Smart Lock", LOCK_ADDRESS, TOPIC};
}

// An independent parser reads what the bridge wrote.
DynamicJsonDocument parsed(const std::string &message) {
    DynamicJsonDocument document(16384);
    const DeserializationError error = deserializeJson(document, message);
    TEST_ASSERT_FALSE_MESSAGE(error, error.c_str());
    return document;
}

// A booted bridge, and Home Assistant as far as it only follows the message that the broker keeps.
struct BridgeWithHomeAssistant {
    BridgeOnFakeBoard board;
    DynamicJsonDocument message{0};

    explicit BridgeWithHomeAssistant(const HomeAssistant::Settings &settings = defaultSettings())
        : board("", HomeAssistant::discoveryMessages(settings)) {
        board.bridge.begin();
        finish();
        message = parsed(board.mqtt.kept(DISCOVERY_TOPIC));
    }

    // Lets everything run that the bridge still has to do.
    void finish() {
        board.runUntil([] { return false; }, 120000);
    }

    // A word or topic of an entity, or what the message says for all entities.
    std::string option(const char *entity, const char *name) {
        JsonVariant value = message["components"][entity][name];
        if (value.isNull())
            value = message[name];
        TEST_ASSERT_TRUE_MESSAGE(value.is<const char *>(), name);
        return value.as<std::string>();
    }

    // Home Assistant sends one of the entity's commands.
    void send(const char *entity, const char *payloadName) {
        TEST_ASSERT_EQUAL_STRING(board.mqtt.subscriptions.back().c_str(), option(entity, "command_topic").c_str());
        board.mqtt.receive(option(entity, payloadName));
    }

    // What the broker keeps on the entity's state topic.
    std::string state(const char *entity) { return board.mqtt.kept(option(entity, "state_topic")); }
};

int movementsSentTo(const FakeSmartLock &lock) {
    int movements = 0;
    for (const std::string &message : lock.receivedMessages)
        if (static_cast<uint8_t>(message[0]) == LOCK_COMMAND_MESSAGE)
            movements++;
    return movements;
}
} // namespace

void setUp() {
    Log::setSink([](Log::Level, const std::string &) {});
    nextRandom = 0;
}

void tearDown() {
    Log::setSink(nullptr);
}

void test_the_broker_keeps_a_message_that_describes_the_lock_after_every_connect() {
    // Given a bridge that has booted
    BridgeWithHomeAssistant home;
    TEST_ASSERT_EQUAL_STRING("eQ-3 Smart Lock", home.message["device"]["name"]);
    TEST_ASSERT_EQUAL_STRING("eQ-3 Smart Lock", home.message["device"]["model"]);
    TEST_ASSERT_EQUAL_STRING("esp32-keyble", home.message["origin"]["name"]);
    TEST_ASSERT_EQUAL_STRING("lock", home.message["components"]["lock"]["platform"]);

    // When the broker restarts and has lost what it kept
    home.board.mqtt.dropSession();
    home.board.mqtt.keep(DISCOVERY_TOPIC, "");
    home.board.bridge.loop();

    // Then it keeps the same message again
    TEST_ASSERT_TRUE(home.message == parsed(home.board.mqtt.kept(DISCOVERY_TOPIC)));
}

void test_lock_unlock_and_open_from_home_assistant_do_what_they_say() {
    const struct {
        const char *payloadName;
        uint8_t before;
        uint8_t after;
    } cases[] = {
        {"payload_lock", FakeSmartLock::STATUS_UNLOCKED, FakeSmartLock::STATUS_LOCKED},
        {"payload_unlock", FakeSmartLock::STATUS_LOCKED, FakeSmartLock::STATUS_UNLOCKED},
        {"payload_open", FakeSmartLock::STATUS_LOCKED, FakeSmartLock::STATUS_OPEN},
    };
    for (const auto &expected : cases) {
        // Given a bridge that Home Assistant knows
        BridgeWithHomeAssistant home;
        home.board.lock.lockStatus = expected.before;

        // When Home Assistant sends the command
        home.send("lock", expected.payloadName);
        home.finish();

        // Then the lock does it once, and the broker was not asked to keep the command
        TEST_ASSERT_EQUAL_MESSAGE(expected.after, home.board.lock.lockStatus, expected.payloadName);
        TEST_ASSERT_EQUAL(1, movementsSentTo(home.board.lock));
        TEST_ASSERT_FALSE(home.message["components"]["lock"]["retain"] | false);
    }
}

void test_every_entity_is_available_until_the_connection_breaks() {
    // Given a bridge that Home Assistant knows
    BridgeWithHomeAssistant home;
    for (JsonPair entity : home.message["components"].as<JsonObject>()) {
        const char *name = entity.key().c_str();
        const std::string topic = home.option(name, "availability_topic");
        TEST_ASSERT_EQUAL_STRING(home.option(name, "payload_available").c_str(), home.board.mqtt.kept(topic).c_str());

        // When the connection breaks
        home.board.mqtt.dropSession();

        // Then the entity is not available until the bridge is back
        TEST_ASSERT_EQUAL_STRING(home.option(name, "payload_not_available").c_str(), home.board.mqtt.kept(topic).c_str());
        home.board.bridge.loop();
    }
}

void test_the_log_shows_the_size_of_the_message_but_not_its_text() {
    for (bool refused : {false, true}) {
        // Given a bridge with a message for the broker
        BridgeOnFakeBoard board("", {{"some/topic", "a long text"}});
        board.mqtt.refusesPublish = refused;
        LogCapture log;

        // When it connects, and the connection takes the message or refuses it
        board.bridge.begin();

        // Then one line names the topic and the size, and none shows the text
        TEST_ASSERT_TRUE(log.contains(refused ? "level=warning area=MQTT event=publish_failed topic=some/topic size=11"
                                              : "level=debug area=MQTT event=published topic=some/topic size=11"));
        TEST_ASSERT_FALSE(log.contains("a long text"));
    }
}

void test_the_lock_state_is_a_clear_answer_or_unknown() {
    const struct {
        uint8_t lockStatus;
        bool inRange;
        const char *option; // the word that Home Assistant takes for this state
        const char *state;  // the word for everybody else
    } cases[] = {
        {FakeSmartLock::STATUS_LOCKED, true, "state_locked", "locked"},
        {FakeSmartLock::STATUS_UNLOCKED, true, "state_unlocked", "unlocked"},
        {FakeSmartLock::STATUS_OPEN, true, "state_open", "open"},
        {FakeSmartLock::STATUS_LOCKED, false, "payload_reset", "timeout"},
        {MOVING, true, "payload_reset", "moving"},
        {7, true, "payload_reset", "unknown"}, // the lock does not say what it is
    };
    for (const auto &expected : cases) {
        // Given a bridge that knows a clear state from its boot
        BridgeWithHomeAssistant home;

        // When a status session ends this way
        home.board.lock.lockStatus = expected.lockStatus;
        home.board.lock.inRange = expected.inRange;
        home.board.mqtt.receive("1");
        home.finish();

        // Then Home Assistant gets its word for it, and the old topic keeps the one it always had
        TEST_ASSERT_EQUAL_STRING(home.option("lock", expected.option).c_str(), home.state("lock").c_str());
        TEST_ASSERT_EQUAL_STRING(expected.state, home.board.mqtt.kept(TOPIC + "/state").c_str());
    }
}

void test_a_movement_shows_its_progress_and_then_the_result_or_unknown() {
    const struct {
        const char *command;
        uint8_t before;
        const char *progress; // the options whose words Home Assistant gets
        const char *result;
    } cases[] = {
        {"3", FakeSmartLock::STATUS_UNLOCKED, "state_locking", "state_locked"},
        {"2", FakeSmartLock::STATUS_LOCKED, "state_unlocking", "state_unlocked"},
        {"4", FakeSmartLock::STATUS_LOCKED, "state_opening", "state_open"},
        {"5", FakeSmartLock::STATUS_LOCKED, "state_unlocking", "state_unlocked"}, // toggle
        {"5", FakeSmartLock::STATUS_UNLOCKED, "state_locking", "state_locked"},
        {"5", FakeSmartLock::STATUS_OPEN, "state_locking", "state_locked"},
    };
    for (const auto &expected : cases) {
        for (bool inRange : {true, false}) {
            // Given a bridge that knows the state of the lock, which may be out of range by now
            BridgeWithHomeAssistant home;
            home.board.lock.lockStatus = expected.before;
            home.send("refresh", "payload_press");
            home.finish();
            home.board.lock.inRange = inRange;

            // When the session of the command starts
            home.board.mqtt.receive(expected.command);
            home.board.runUntil([&] { return !home.board.wifi.enabled; });

            // Then Home Assistant has the word for the movement, and after the session the result
            TEST_ASSERT_EQUAL_STRING(home.option("lock", expected.progress).c_str(), home.state("lock").c_str());
            home.finish();
            TEST_ASSERT_EQUAL_STRING(home.option("lock", inRange ? expected.result : "payload_reset").c_str(),
                                     home.state("lock").c_str());
        }
    }
}

void test_the_refresh_button_only_asks_for_the_status() {
    // Given an idle bridge, and a lock that was turned by hand since
    BridgeWithHomeAssistant home;
    home.board.lock.lockStatus = FakeSmartLock::STATUS_UNLOCKED;
    const int scans = home.board.lock.scans;

    // When the button is pressed
    home.send("refresh", "payload_press");
    home.finish();

    // Then one session brings the new state, and nothing that moves the lock was sent
    TEST_ASSERT_EQUAL(scans + 1, home.board.lock.scans);
    TEST_ASSERT_EQUAL_STRING(home.option("lock", "state_unlocked").c_str(), home.state("lock").c_str());
    TEST_ASSERT_EQUAL(0, movementsSentTo(home.board.lock));
    TEST_ASSERT_FALSE(home.message["components"]["refresh"]["retain"] | false);
}

void test_the_battery_entity_is_on_when_the_battery_is_low() {
    for (bool low : {false, true}) {
        // Given a lock with a good or a low battery
        BridgeWithHomeAssistant home;
        home.board.lock.battery = low ? FakeSmartLock::BATTERY_LOW : FakeSmartLock::BATTERY_OK;

        // When the bridge has asked for the status
        home.send("refresh", "payload_press");
        home.finish();

        // Then the entity is on for a low battery, as Home Assistant's battery class wants it
        TEST_ASSERT_EQUAL_STRING("battery", home.option("battery", "device_class").c_str());
        TEST_ASSERT_EQUAL_STRING(home.option("battery", low ? "payload_on" : "payload_off").c_str(),
                                 home.state("battery").c_str());
    }
}

void test_the_signal_entity_shows_how_well_the_lock_is_heard() {
    // Given a lock that is heard at -83 dBm
    BridgeWithHomeAssistant home;
    home.board.lock.rssi = -83;

    // When the bridge has asked for the status
    home.send("refresh", "payload_press");
    home.finish();

    // Then the diagnostic entity has the value and its unit
    TEST_ASSERT_EQUAL_STRING("-83", home.state("signal").c_str());
    TEST_ASSERT_EQUAL_STRING("dBm", home.option("signal", "unit_of_measurement").c_str());
    TEST_ASSERT_EQUAL_STRING("signal_strength", home.option("signal", "device_class").c_str());
    TEST_ASSERT_EQUAL_STRING("diagnostic", home.option("signal", "entity_category").c_str());
}

void test_the_busy_entity_is_on_during_a_session() {
    // Given an idle bridge
    BridgeWithHomeAssistant home;
    TEST_ASSERT_EQUAL_STRING(home.option("busy", "payload_off").c_str(), home.state("busy").c_str());

    // When a session runs
    home.send("refresh", "payload_press");
    home.board.runUntil([&] { return !home.board.wifi.enabled; });

    // Then the diagnostic entity is on until the result is there
    TEST_ASSERT_EQUAL_STRING(home.option("busy", "payload_on").c_str(), home.state("busy").c_str());
    TEST_ASSERT_EQUAL_STRING("diagnostic", home.option("busy", "entity_category").c_str());
    home.finish();
    TEST_ASSERT_EQUAL_STRING(home.option("busy", "payload_off").c_str(), home.state("busy").c_str());
}

void test_the_identifiers_come_from_the_address_of_the_lock() {
    // Given an address in upper case, another topic and another name
    HomeAssistant::Settings settings = defaultSettings();
    settings.lockAddress = "00:1A:22:AA:BB:CC";
    settings.deviceName = "Front door";
    settings.mqttTopic = "another/topic";

    // When the message is made
    const std::vector<RetainedMessage> messages = HomeAssistant::discoveryMessages(settings);

    // Then it has the topic and the identifiers that this lock always has
    TEST_ASSERT_EQUAL(1, messages.size());
    TEST_ASSERT_EQUAL_STRING(DISCOVERY_TOPIC.c_str(), messages[0].topic.c_str());
    DynamicJsonDocument message = parsed(messages[0].message);
    TEST_ASSERT_EQUAL_STRING("keyble_001a22aabbcc", message["device"]["identifiers"]);
    std::set<std::string> ids;
    for (JsonPair entity : message["components"].as<JsonObject>())
        ids.insert(entity.value()["unique_id"].as<std::string>());
    const std::set<std::string> expected = {"keyble_001a22aabbcc_lock", "keyble_001a22aabbcc_battery",
                                            "keyble_001a22aabbcc_signal", "keyble_001a22aabbcc_busy",
                                            "keyble_001a22aabbcc_refresh"};
    TEST_ASSERT_TRUE(expected == ids);
}

// Home Assistant takes the entity IDs, which automations use, from the platform and the name.
void test_each_entity_has_its_platform_and_name() {
    const struct {
        const char *entity;
        const char *platform;
        const char *name; // none: the entity has the device's name
    } cases[] = {
        {"lock", "lock", nullptr},
        {"battery", "binary_sensor", "Battery"},
        {"signal", "sensor", "Bluetooth signal"},
        {"busy", "binary_sensor", "Busy"},
        {"refresh", "button", "Refresh status"},
    };

    // Given a bridge that has booted
    BridgeWithHomeAssistant home;

    // When Home Assistant reads the entities
    const JsonObject components = home.message["components"];

    // Then there are these five. A lock without the member would be named after its platform.
    TEST_ASSERT_EQUAL(5, components.size());
    for (const auto &expected : cases) {
        const JsonObject entity = components[expected.entity];
        TEST_ASSERT_EQUAL_STRING_MESSAGE(expected.platform, entity["platform"], expected.entity);
        TEST_ASSERT_TRUE_MESSAGE(entity.containsKey("name"), expected.entity);
        if (expected.name)
            TEST_ASSERT_EQUAL_STRING_MESSAGE(expected.name, entity["name"], expected.entity);
        else
            TEST_ASSERT_TRUE_MESSAGE(entity["name"].isNull(), expected.entity);
    }
}

void test_the_device_shows_the_firmware_of_the_bridge() {
    // Given a bridge with a certain firmware
    HomeAssistant::Settings settings = defaultSettings();
    settings.firmwareVersion = "a296877-dirty";

    // When it has booted
    BridgeWithHomeAssistant home(settings);

    // Then Home Assistant gets that version for the device
    TEST_ASSERT_EQUAL_STRING("a296877-dirty", home.message["device"]["sw_version"]);
}

void test_an_address_that_is_not_valid_gives_a_warning_and_no_message() {
    for (const char *address : {"", "001a22aabbcc", "00:1a:22:aa:bb:c", "00:1a:22:aa:bb:cc:", "00-1a-22-aa-bb-cc",
                                "00:1a:22:aa:bb:cg", "0:01a:22:aa:bb:cc"}) {
        // Given settings with this address
        HomeAssistant::Settings settings = defaultSettings();
        settings.lockAddress = address;
        LogCapture log;

        // When the message is made
        const std::vector<RetainedMessage> messages = HomeAssistant::discoveryMessages(settings);

        // Then there is none, and the log says why
        TEST_ASSERT_EQUAL_MESSAGE(0, messages.size(), address);
        TEST_ASSERT_EQUAL(1, log.count("level=warning area=MQTT event=discovery_skipped reason=lock_address_invalid"));
    }
}

void test_without_discovery_the_broker_forgets_the_device() {
    // Given a broker that keeps the message of an earlier build, and a build without discovery
    HomeAssistant::Settings settings = defaultSettings();
    settings.discovery = false;
    BridgeOnFakeBoard board("", HomeAssistant::discoveryMessages(settings));
    board.mqtt.keep(DISCOVERY_TOPIC, "the old message");

    // When the bridge connects
    board.bridge.begin();

    // Then the broker keeps nothing on that topic any more
    TEST_ASSERT_EQUAL_STRING("", board.mqtt.kept(DISCOVERY_TOPIC).c_str());
}

void test_names_and_topics_arrive_as_they_are_set() {
    // Given a name and a topic with everything that JSON gives a meaning
    HomeAssistant::Settings settings = defaultSettings();
    settings.deviceName = "T\xC3\xBCr \"1\" \\ {[,:]}";
    settings.mqttTopic = "home/\"door\"\\\t\x01";

    // When the message is made
    DynamicJsonDocument message = parsed(HomeAssistant::discoveryMessages(settings)[0].message);

    // Then a parser reads the same text again
    TEST_ASSERT_EQUAL_STRING(settings.deviceName.c_str(), message["device"]["name"]);
    TEST_ASSERT_EQUAL_STRING((settings.mqttTopic + "/command").c_str(), message["components"]["lock"]["command_topic"]);
}

// What the compiler says about the settings header with these macros; empty when it builds.
std::string compileSettingsWith(const std::string &macros) {
    const std::string command =
        "g++ -std=c++11 -fsyntax-only -x c++ " + macros + " lib/HomeAssistant/HomeAssistantSettings.h 2>&1";
    FILE *compiler = popen(command.c_str(), "r");
    TEST_ASSERT_NOT_NULL(compiler);
    std::string output;
    char part[256];
    while (fgets(part, sizeof(part), compiler))
        output += part;
    return pclose(compiler) == 0 ? "" : output;
}

void test_a_setting_that_is_not_allowed_fails_the_build_with_a_clear_message() {
    const struct {
        const char *macro;
        const char *message;
    } cases[] = {
        {"-DHA_DISCOVERY=2", "HA_DISCOVERY must be 0 or 1"},
        {"-DHA_DISCOVERY=-1", "HA_DISCOVERY must be 0 or 1"},
        {"-DHA_DISCOVERY_PREFIX='\"\"'", "HA_DISCOVERY_PREFIX must be a topic"},
        {"-DHA_DISCOVERY_PREFIX='\"home/+\"'", "HA_DISCOVERY_PREFIX must be a topic"},
        {"-DHA_DISCOVERY_PREFIX='\"home/#\"'", "HA_DISCOVERY_PREFIX must be a topic"},
        {"-DHA_DISCOVERY_PREFIX='\"home/\"'", "HA_DISCOVERY_PREFIX must be a topic"},
        {"-DHA_DISCOVERY_PREFIX='\"ho\\tme\"'", "HA_DISCOVERY_PREFIX must be a topic"},
        {"-DHA_DEVICE_NAME='\"\"'", "HA_DEVICE_NAME must not be empty"},
        {"-DHA_DEVICE_NAME='\"Front\\ndoor\"'", "HA_DEVICE_NAME must not be empty"},
    };
    for (const auto &expected : cases)
        TEST_ASSERT_TRUE_MESSAGE(compileSettingsWith(expected.macro).find(expected.message) != std::string::npos,
                                 expected.macro);
}

void test_allowed_settings_and_no_settings_build() {
    for (const char *macros : {"", "-DHA_DISCOVERY=0", "-DHA_DISCOVERY=1", "-DHA_DISCOVERY_PREFIX='\"my/prefix 1\"'",
                               "-DHA_DEVICE_NAME='\"T\xC3\xBCr \\\"1\\\"\"'"})
        TEST_ASSERT_EQUAL_STRING("", compileSettingsWith(macros).c_str());
}

void test_the_settings_have_their_defaults() {
    TEST_ASSERT_EQUAL(1, HA_DISCOVERY);
    TEST_ASSERT_EQUAL_STRING("homeassistant", HA_DISCOVERY_PREFIX);
    TEST_ASSERT_EQUAL_STRING("eQ-3 Smart Lock", HA_DEVICE_NAME);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_broker_keeps_a_message_that_describes_the_lock_after_every_connect);
    RUN_TEST(test_lock_unlock_and_open_from_home_assistant_do_what_they_say);
    RUN_TEST(test_every_entity_is_available_until_the_connection_breaks);
    RUN_TEST(test_the_log_shows_the_size_of_the_message_but_not_its_text);
    RUN_TEST(test_the_lock_state_is_a_clear_answer_or_unknown);
    RUN_TEST(test_a_movement_shows_its_progress_and_then_the_result_or_unknown);
    RUN_TEST(test_the_refresh_button_only_asks_for_the_status);
    RUN_TEST(test_the_battery_entity_is_on_when_the_battery_is_low);
    RUN_TEST(test_the_signal_entity_shows_how_well_the_lock_is_heard);
    RUN_TEST(test_the_busy_entity_is_on_during_a_session);
    RUN_TEST(test_the_identifiers_come_from_the_address_of_the_lock);
    RUN_TEST(test_each_entity_has_its_platform_and_name);
    RUN_TEST(test_the_device_shows_the_firmware_of_the_bridge);
    RUN_TEST(test_an_address_that_is_not_valid_gives_a_warning_and_no_message);
    RUN_TEST(test_without_discovery_the_broker_forgets_the_device);
    RUN_TEST(test_names_and_topics_arrive_as_they_are_set);
    RUN_TEST(test_a_setting_that_is_not_allowed_fails_the_build_with_a_clear_message);
    RUN_TEST(test_allowed_settings_and_no_settings_build);
    RUN_TEST(test_the_settings_have_their_defaults);
    return UNITY_END();
}
