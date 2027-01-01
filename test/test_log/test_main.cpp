#include <climits>
#include <cstdint>
#include <string>
#include <unity.h>
#include "Log.h"
#include "LogCapture.h"

void setUp() {}

void tearDown() {}

void test_every_level_writes_one_complete_line_at_once() {
    // Given
    struct {
        void (*log)(const char *, const char *, Log::Fields);
        Log::Level level;
        const char *line;
    } cases[] = {
        {Log::error, Log::Level::Error, "level=error area=BLE event=lock_found"},
        {Log::warning, Log::Level::Warning, "level=warning area=BLE event=lock_found"},
        {Log::info, Log::Level::Info, "level=info area=BLE event=lock_found"},
        {Log::debug, Log::Level::Debug, "level=debug area=BLE event=lock_found"},
        {Log::trace, Log::Level::Trace, "level=trace area=BLE event=lock_found"},
    };
    for (const auto &expected : cases) {
        LogCapture log;

        // When something is logged at this level
        expected.log("BLE", "lock_found", {});

        // Then the sink has the whole line, in one call
        TEST_ASSERT_EQUAL(1, log.entries.size());
        TEST_ASSERT_TRUE(expected.level == log.entries[0].level);
        TEST_ASSERT_EQUAL_STRING(expected.line, log.entries[0].line.c_str());
    }
}

void test_fields_follow_in_order_with_text_and_numbers() {
    // Given
    const std::string address = "00:1a:22:aa:bb:cc";
    const uint8_t type = 0x83;
    LogCapture log;

    // When fields of different types are logged
    Log::info("BLE", "lock_found", {{"address", address}, {"rssi", -60}, {"type", type}, {"state", "locked"}});

    // Then they are written in the given order, plain values without quotes
    TEST_ASSERT_EQUAL_STRING(
        "level=info area=BLE event=lock_found address=00:1a:22:aa:bb:cc rssi=-60 type=131 state=locked",
        log.entries.at(0).line.c_str());
}

void test_extreme_numbers_are_written_in_full() {
    // Given
    LogCapture log;

    // When the limits of the number types are logged
    Log::info("Log", "numbers", {{"zero", 0}, {"lowest", LLONG_MIN}, {"highest", LLONG_MAX}, {"unsigned", UINT32_MAX}});

    // Then no digit is lost
    TEST_ASSERT_EQUAL_STRING("level=info area=Log event=numbers zero=0 lowest=-9223372036854775808 "
                             "highest=9223372036854775807 unsigned=4294967295",
                             log.entries.at(0).line.c_str());
}

void test_special_values_are_quoted_and_escaped() {
    // Given
    struct {
        std::string value;
        const char *written;
    } cases[] = {
        {"", R"("")"},
        {"my network", R"("my network")"},
        {"say \"hi\"", R"("say \"hi\"")"},
        {"a=b", R"("a=b")"},
        {"back\\slash", R"("back\\slash")"},
        {"tab\tend", R"("tab\tend")"},
        {std::string("nul\0end", 7), R"("nul\u0000end")"},
        {"\x1B[31m", R"("\u001B[31m")"},
        {"\x7F", R"("\u007F")"},
        {"Caf\xC3\xA9", R"("Caf\u00C3\u00A9")"},
    };
    for (const auto &expected : cases) {
        LogCapture log;

        // When the value is logged
        Log::info("WiFi", "joined", {{"ssid", expected.value}});

        // Then it is one quoted value
        std::string line = std::string("level=info area=WiFi event=joined ssid=") + expected.written;
        TEST_ASSERT_EQUAL_STRING(line.c_str(), log.entries.at(0).line.c_str());
    }
}

void test_a_value_cannot_start_a_second_line() {
    // Given a value that tries to forge a line
    const std::string forged = "x\r\nlevel=error area=Boot event=restart";
    LogCapture log;

    // When it is logged
    Log::warning("Command", "command_unknown", {{"payload", forged}});

    // Then it stays inside one quoted value on one line
    TEST_ASSERT_EQUAL(1, log.entries.size());
    TEST_ASSERT_EQUAL_STRING("level=warning area=Command event=command_unknown "
                             "payload=\"x\\r\\nlevel=error area=Boot event=restart\"",
                             log.entries.at(0).line.c_str());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_every_level_writes_one_complete_line_at_once);
    RUN_TEST(test_fields_follow_in_order_with_text_and_numbers);
    RUN_TEST(test_extreme_numbers_are_written_in_full);
    RUN_TEST(test_special_values_are_quoted_and_escaped);
    RUN_TEST(test_a_value_cannot_start_a_second_line);
    return UNITY_END();
}
