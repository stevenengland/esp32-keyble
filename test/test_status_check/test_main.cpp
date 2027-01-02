#include <functional>
#include <string>
#include <unity.h>
#include <utility>
#include <vector>
#include "Bridge.h"
#include "BridgeOnFakeBoard.h"
#include "Compiler.h"
#include "Log.h"
#include "LogCapture.h"
#include "SessionStart.h"

void setUp() {
    Log::setSink([](Log::Level, const std::string &) {});
    nextRandom = 0;
}

void tearDown() {
    Log::setSink(nullptr);
}

const uint32_t MINUTE_MS = 60 * SECOND_MS;

void test_the_lock_is_checked_60_minutes_after_the_end_of_any_session_with_a_clear_answer() {
    for (const char *command : {"1", "3"}) {
        // Given a bridge without Home Assistant whose last session has just ended, and a lock turned by hand
        SessionStart start(FakeSmartLock::STATUS_LOCKED);
        start.board.mqtt.receive(command);
        start.run(0, nullptr);
        start.board.runUntil([&] { return start.board.wifi.enabled; });
        const uint32_t endedAt = start.board.clock.millis();
        start.finish();
        start.forgetThePast();
        start.board.lock.receivedMessages.clear();
        start.board.lock.lockStatus = FakeSmartLock::STATUS_OPEN;

        // When 60 minutes have passed since then
        start.board.clock.advance(endedAt + 60 * MINUTE_MS - SECOND_MS - start.board.clock.millis());
        start.board.runUntil([&] { return !start.board.wifi.enabled; }, 800);
        TEST_ASSERT_EQUAL_STRING("", start.sessions().c_str());
        start.board.runUntil([&] { return !start.board.wifi.enabled; }, 3 * SECOND_MS);
        start.finish();

        // Then one status session brings the new state, and the lock got nothing but a status request
        TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
        TEST_ASSERT_EQUAL(1, start.board.lock.countMessages(FakeSmartLock::STATUS_REQUEST));
        TEST_ASSERT_EQUAL(0, start.board.lock.countMessages(FakeSmartLock::COMMAND));
        const std::vector<std::string> expected = {"open"};
        TEST_ASSERT_TRUE(expected == start.board.publishedOn("/lock_state"));
    }
}

// An idle bridge whose regular check is due, or a retry when it has lost track of the state of the lock.
struct CheckStart : SessionStart {
    explicit CheckStart(uint8_t lockStatus, bool stateKnown = true) : SessionStart(lockStatus) {
        if (!stateKnown)
            bootWithUnknownLockState(board); // boots once more, with the lock out of range
        finish();
        forgetThePast();
        board.lock.receivedMessages.clear();
        board.clock.advance(60 * MINUTE_MS);
    }
};

// Lets both retries fail, so that the regular check is due while the state is still unknown.
void letBothRetriesFail(CheckStart &start) {
    start.board.lock.inRange = false;
    start.board.runUntil([] { return false; }, 20 * MINUTE_MS); // both fit into this
    start.board.lock.inRange = true;
    start.forgetThePast();
    start.board.lock.receivedMessages.clear();
    start.board.clock.advance(60 * MINUTE_MS);
}

void test_a_command_that_arrives_before_wifi_goes_off_takes_the_place_of_a_check() {
    const std::pair<const char *, const char *> commands[] = {{"1", "status"}, {"2", "unlock"}, {"3", "lock"},
                                                              {"4", "open"},   {"5", "toggle"}, {"6", "pair"}};
    for (const auto &command : commands) {
        for (int step = 1; step <= SessionStart::STEPS; step++) {
            // Given an idle bridge that starts a check
            CheckStart start(FakeSmartLock::STATUS_LOCKED);

            // When a command arrives in one of the steps before WiFi goes off
            start.run(step, [&] { start.board.mqtt.receive(command.first); });
            start.finish();

            // Then only the command runs, and the next check waits for its time
            TEST_ASSERT_EQUAL_STRING(command.second, start.sessions().c_str());
        }
    }
}

void test_what_arrives_together_before_wifi_goes_off_leaves_no_check_behind() {
    const struct {
        std::vector<std::string> commands;
        const char *stateKnown; // the sessions
        const char *stateUnknown;
    } cases[] = {
        {{"1", "1"}, "status", "status"},
        {{"4", "4"}, "open", "open"},
        {{"5", "5"}, "status", "status"}, // cancelled
        {{"5", "5", "5"}, "status toggle", "status toggle"},
        {{"1", "5"}, "status toggle", "status toggle"},
        {{"5", "1"}, "toggle status", "status toggle status"},
        {{"5", "3"}, "toggle lock", "status toggle lock"},
        {{"3", "5"}, "lock toggle", "lock toggle"},
        {{"0", "", "x"}, "status", "status"}, // no command, so the check itself
    };
    const struct {
        bool stateKnown;
        bool retriesFailed;
        const char *due;
    } starts[] = {
        {true, false, "event=status_check_due"},
        {false, false, "event=status_retry_due"},
        {false, true, "event=status_check_due"},
    };
    for (const auto &expected : cases) {
        for (const auto &from : starts) {
            // Given an idle bridge that starts a check, or the retry that is due instead
            CheckStart start(FakeSmartLock::STATUS_LOCKED, from.stateKnown);
            if (from.retriesFailed)
                letBothRetriesFail(start);

            // When several messages arrive in the last step before WiFi goes off
            start.run(SessionStart::STEPS, [&] {
                for (const std::string &command : expected.commands)
                    start.board.mqtt.receive(command);
            });
            start.finish();

            // Then it was that session, and they run as they would without it
            TEST_ASSERT_EQUAL(1, start.log.count(from.due));
            TEST_ASSERT_EQUAL_STRING(from.stateKnown ? expected.stateKnown : expected.stateUnknown,
                                     start.sessions().c_str());
        }
    }
}

void test_a_command_that_the_broker_kept_does_not_take_the_place_of_a_check() {
    // Given an idle bridge that starts a check
    CheckStart start(FakeSmartLock::STATUS_LOCKED);

    // When an "open" that the broker had kept arrives before WiFi goes off
    start.run(SessionStart::STEPS, [&] { start.board.mqtt.incoming.push_back({"4", true}); });
    start.finish();

    // Then the check runs and the door stays closed
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
    TEST_ASSERT_EQUAL(0, start.board.lock.countMessages(FakeSmartLock::COMMAND));
}

void test_a_check_waits_until_the_bridge_is_connected() {
    for (bool wifiDrops : {false, true}) {
        for (bool stateKnown : {true, false}) { // without it a retry is due
            // Given a bridge that loses WiFi or the broker when a check is due
            CheckStart start(FakeSmartLock::STATUS_LOCKED, stateKnown);
            if (wifiDrops)
                start.board.wifi.dropConnection();
            else
                start.board.mqtt.dropSession();
            start.board.mqtt.connectFailures = 2;
            const int attempts = start.board.mqtt.connectAttempts;

            // When it gets its connections back
            start.board.runUntil([&] { return !start.board.wifi.enabled; });

            // Then the check starts only behind the last attempt
            TEST_ASSERT_EQUAL(attempts + 3, start.board.mqtt.connectAttempts);
            start.finish();
            TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
        }
    }
}

void test_a_check_waits_until_every_message_is_read() {
    for (bool stateKnown : {true, false}) { // without it a retry is due
        // Given an idle bridge for which a check is due, and a "lock" behind more messages than one pass reads
        CheckStart start(FakeSmartLock::STATUS_UNLOCKED, stateKnown);
        for (int i = 0; i < 100; i++)
            start.board.mqtt.receive("0");
        start.board.mqtt.receive("3");

        // When the bridge goes on
        start.finish();

        // Then "lock" is not lost, and no check ran in front of it
        TEST_ASSERT_EQUAL_STRING("lock", start.sessions().c_str());
    }
}

void test_the_watchdog_is_fed_before_a_check_looks_for_commands() {
    // Given an idle bridge for which a check is due, and a read that took 15 seconds
    CheckStart start(FakeSmartLock::STATUS_LOCKED);
    std::vector<uint32_t> unfedMs;
    start.board.mqtt.onMessage = [&](const std::string &, bool) {
        unfedMs.push_back(start.board.board.unfedMs());
        start.board.clock.advance(unfedMs.size() == 1 ? 15 * SECOND_MS : 0);
    };
    start.board.mqtt.receive("0");
    start.board.mqtt.receive("0");

    // When the bridge looks for a command before it starts the check
    start.run(0, nullptr);

    // Then the watchdog has its full period for that
    TEST_ASSERT_EQUAL_UINT32(0, unfedMs.at(1));
}

void test_a_connection_that_ends_while_a_check_looks_for_commands_comes_back_first() {
    // Given an idle bridge for which a check is due, with two messages to read in front of it
    CheckStart start(FakeSmartLock::STATUS_LOCKED);
    int messages = 0;
    start.board.mqtt.onMessage = [&](const std::string &, bool) {
        if (++messages == 2)
            start.board.mqtt.dropSession();
    };
    start.board.mqtt.receive("0");
    start.board.mqtt.receive("0");
    const int attempts = start.board.mqtt.connectAttempts;

    // When the connection ends with the second one
    start.board.runUntil([&] { return !start.board.wifi.enabled; });

    // Then the bridge connects again before it starts the check
    TEST_ASSERT_EQUAL(attempts + 1, start.board.mqtt.connectAttempts);
    start.finish();
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
}

void test_the_interval_is_right_when_the_clock_wraps() {
    // Given a bridge whose last session ends 30 minutes before its clock starts again at 0
    SessionStart start;
    start.board.clock.advance(UINT32_MAX - 30 * MINUTE_MS - start.board.clock.millis());
    start.board.startedAt = start.board.clock.millis();
    start.finish();
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
    start.forgetThePast();

    // When 50 minutes pass, and then another 15
    start.board.clock.advance(50 * MINUTE_MS);
    start.finish();
    const std::string tooEarly = start.sessions();
    start.board.clock.advance(15 * MINUTE_MS);
    start.finish();

    // Then the check comes only behind the whole interval, and once
    TEST_ASSERT_EQUAL_STRING("", tooEarly.c_str());
    TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
}

// What the compiler says about the settings header with these macros; empty when it builds.
std::string compileSettingsWith(const std::string &macros) {
    return compilerOutput(macros + " lib/Bridge/BridgeSettings.h");
}

void test_an_interval_that_is_not_allowed_fails_the_build_with_a_clear_message() {
    for (const char *minutes : {"-5", "1", "4", "10081", "4294967356", "0.5", "60.5"})
        TEST_ASSERT_TRUE_MESSAGE(compileSettingsWith(std::string("-DSTATUS_CHECK_INTERVAL_MIN=") + minutes)
                                         .find("STATUS_CHECK_INTERVAL_MIN must be 0") != std::string::npos,
                                 minutes);
}

void test_an_allowed_interval_and_no_interval_build() {
    for (const char *macro : {"", "-DSTATUS_CHECK_INTERVAL_MIN=0", "-DSTATUS_CHECK_INTERVAL_MIN=5",
                              "-DSTATUS_CHECK_INTERVAL_MIN=10080"})
        TEST_ASSERT_EQUAL_STRING("", compileSettingsWith(macro).c_str());
}

void test_the_interval_is_60_minutes_by_default() {
    TEST_ASSERT_EQUAL(60, STATUS_CHECK_INTERVAL_MIN);
}

void test_the_interval_can_be_set_and_0_switches_the_checks_off() {
    for (uint32_t minutes : {0, 5, 10080}) {
        // Given a booted bridge with this interval
        LogCapture log;
        BridgeOnFakeBoard board("", {}, minutes);
        board.bridge.begin();
        board.runUntil([&] { return board.published("/task", "waiting"); });
        const auto pass = [&](uint32_t ms) {
            board.clock.advance(ms);
            board.startedAt = board.clock.millis();
            board.runUntil([] { return false; }, 100 * SECOND_MS);
        };

        // When its time is almost over, or a week when it has none, and then over
        pass((minutes ? minutes : 10080) * MINUTE_MS - 3 * MINUTE_MS);
        const int early = log.count("event=session_started");
        pass(3 * MINUTE_MS);

        // Then the request at boot is followed by one check, or by none at 0
        TEST_ASSERT_EQUAL(1, early);
        TEST_ASSERT_EQUAL(minutes ? 2 : 1, log.count("event=session_started"));
    }
}

// How the lock fails to give a clear answer.
void outOfReach(FakeSmartLock &lock) { lock.inRange = false; }
void keepsItsAnswers(FakeSmartLock &lock) { lock.statusInfoAnswersToLose = 1000; } // but it moves
void doesNotKnowItsState(FakeSmartLock &lock) { lock.lockStatus = 0; }
void keepsMoving(FakeSmartLock &lock) { lock.lockStatus = 1; }

void answersAgain(FakeSmartLock &lock) {
    lock.inRange = true;
    lock.statusInfoAnswersToLose = 0;
}

// A bridge whose session for a command has just ended without a clear answer.
struct FailedSession : SessionStart {
    uint32_t endedAt = 0; // the last session

    explicit FailedSession(const std::string &command, void (*fail)(FakeSmartLock &) = outOfReach,
                           uint8_t lockStatus = FakeSmartLock::STATUS_LOCKED,
                           uint32_t statusCheckIntervalMin = STATUS_CHECK_INTERVAL_MIN)
        : SessionStart(lockStatus, statusCheckIntervalMin) {
        fail(board.lock);
        runSessionFor(command);
    }

    // The same after the status request at boot, for a lock that is out of reach.
    explicit FailedSession(uint32_t statusCheckIntervalMin)
        : SessionStart(FakeSmartLock::STATUS_LOCKED, statusCheckIntervalMin, outOfReach),
          endedAt(board.radio.poweredOffAt) {} // two seconds before its end

    // Returns at the moment when the session has ended.
    void runSessionFor(const std::string &command) {
        board.mqtt.receive(command);
        run(0, nullptr);
        waitForTheEnd();
    }

    void waitForTheEnd() {
        board.runUntil([&] { return board.wifi.enabled; });
        endedAt = board.clock.millis();
        forgetThePast();
        board.lock.receivedMessages.clear();
    }

    // Lets the time pass. Returns how many whole minutes lay between the sessions: from the end of one to the
    // start of the next, oldest first, separated by spaces.
    std::string minutesBetweenSessions(uint32_t ms) {
        std::string minutes;
        const uint32_t start = board.clock.millis();
        board.startedAt = start;
        while (board.clock.millis() - start < ms) {
            const bool wasOn = board.wifi.enabled;
            board.runUntil([] { return false; }, 10);
            if (wasOn && !board.wifi.enabled)
                minutes += (minutes.empty() ? "" : " ") + std::to_string((board.clock.millis() - endedAt) / MINUTE_MS);
            else if (!wasOn && board.wifi.enabled)
                endedAt = board.clock.millis();
            else if (wasOn)
                board.clock.advance(SECOND_MS);
        }
        return minutes;
    }
};

// Lets this movement fail, and the lock answer again in the first or in the second retry.
void assertRetriesOnlyAskForTheStatus(const char *command) {
    for (auto fail : {outOfReach, keepsItsAnswers}) {
        for (int answeredRetry : {1, 2}) {
            // Given a movement that got no answer
            FailedSession start(command, fail);
            const uint8_t lockStatus = start.board.lock.lockStatus;

            // When the lock answers again
            std::string minutes = answeredRetry == 2 ? start.minutesBetweenSessions(8 * MINUTE_MS) + " " : "";
            answersAgain(start.board.lock);
            minutes += start.minutesBetweenSessions(75 * MINUTE_MS);

            // Then the clear answer ends the retries
            TEST_ASSERT_EQUAL_STRING(answeredRetry == 1 ? "5 60" : "5 5 60", minutes.c_str());

            // And nothing but status requests has reached the lock, also after that answer
            for (const std::string &message : start.board.lock.receivedMessages)
                TEST_ASSERT_TRUE(static_cast<uint8_t>(message[0]) == FakeSmartLock::CONNECTION_REQUEST ||
                                 static_cast<uint8_t>(message[0]) == FakeSmartLock::STATUS_REQUEST);
            TEST_ASSERT_GREATER_OR_EQUAL(2, start.board.lock.countMessages(FakeSmartLock::STATUS_REQUEST));
            TEST_ASSERT_EQUAL(lockStatus, start.board.lock.lockStatus);
            TEST_ASSERT_TRUE(start.board.published("/lock_state", lockStatusName(lockStatus)));
        }
    }
}

void test_the_retries_after_a_failed_lock_only_ask_for_the_status() { assertRetriesOnlyAskForTheStatus("3"); }
void test_the_retries_after_a_failed_unlock_only_ask_for_the_status() { assertRetriesOnlyAskForTheStatus("2"); }
void test_the_retries_after_a_failed_open_only_ask_for_the_status() { assertRetriesOnlyAskForTheStatus("4"); }
void test_the_retries_after_a_failed_toggle_only_ask_for_the_status() { assertRetriesOnlyAskForTheStatus("5"); }

// A session that the bridge starts by itself behind a failed command: how long it runs on with the lock out of
// reach, how long it then takes until the session is due, and the line that names it.
struct OwnSession {
    uint32_t failingMs;
    uint32_t waitMs;
    const char *due;
};

const OwnSession FIRST_RETRY = {0, 5 * MINUTE_MS, "event=status_retry_due"};
// Both retries fit into the 20 minutes and fail, so a whole interval is next.
const OwnSession CHECK_BEHIND_FAILED_RETRIES = {20 * MINUTE_MS, 60 * MINUTE_MS, "event=status_check_due"};

// "toggle" takes the place of such a session, which starts while the bridge does not know the state of the lock.
void assertAToggleMovesNothingBeforeAClearAnswer(const char *failedCommand, const OwnSession &session) {
    const struct {
        uint8_t lockStatus;
        bool inRange;
        const char *sessions;
        uint8_t after;
    } cases[] = {
        {FakeSmartLock::STATUS_LOCKED, true, "status toggle", FakeSmartLock::STATUS_UNLOCKED},
        {FakeSmartLock::STATUS_UNLOCKED, true, "status toggle", FakeSmartLock::STATUS_LOCKED},
        {FakeSmartLock::STATUS_OPEN, true, "status toggle", FakeSmartLock::STATUS_LOCKED},
        {0, true, "status", 0}, // in range, but it does not know its state
        {1, true, "status", 1}, // moving
        {FakeSmartLock::STATUS_LOCKED, false, "status", FakeSmartLock::STATUS_LOCKED},
    };
    for (const auto &expected : cases) {
        for (int step = 1; step <= SessionStart::STEPS; step++) {
            // Given a bridge that lost track of the lock state and starts this session
            FailedSession start(failedCommand);
            start.minutesBetweenSessions(session.failingMs);
            start.board.lock.lockStatus = expected.lockStatus;
            start.board.lock.inRange = expected.inRange;
            start.finish();
            start.forgetThePast();
            start.board.clock.advance(session.waitMs);

            // When "toggle" arrives in one of the steps before WiFi goes off
            start.run(step, [&] { start.board.mqtt.receive("5"); });
            start.board.runUntil([&] { return start.board.wifi.enabled; });

            // Then it was that session, and it only asks for the state
            TEST_ASSERT_EQUAL(1, start.log.count(session.due));
            TEST_ASSERT_EQUAL_STRING("status", start.sessions().c_str());
            TEST_ASSERT_EQUAL(0, start.board.lock.countMessages(FakeSmartLock::COMMAND));

            // And the lock moves only when it gave a clear answer, away from that state
            start.finish();
            TEST_ASSERT_EQUAL_STRING(expected.sessions, start.sessions().c_str());
            TEST_ASSERT_EQUAL(expected.lockStatus == expected.after ? 0 : 1,
                              start.board.lock.countMessages(FakeSmartLock::COMMAND));
            TEST_ASSERT_EQUAL(expected.after, start.board.lock.lockStatus);
        }
    }
}

void test_a_toggle_that_takes_the_place_of_a_check_moves_nothing_before_a_clear_answer() {
    assertAToggleMovesNothingBeforeAClearAnswer("3", CHECK_BEHIND_FAILED_RETRIES);
}

void test_a_toggle_that_takes_the_place_of_a_retry_moves_nothing_before_a_clear_answer() {
    for (const char *failedCommand : {"2", "3", "4", "5"})
        assertAToggleMovesNothingBeforeAClearAnswer(failedCommand, FIRST_RETRY);
}

void test_the_status_is_asked_for_twice_more_after_any_session_without_a_clear_answer() {
    const std::pair<const char *, void (*)(FakeSmartLock &)> cases[] = {
        {"1", outOfReach}, {"2", outOfReach}, {"3", outOfReach},          {"4", outOfReach}, {"5", outOfReach},
        {"6", outOfReach}, {"1", keepsMoving}, {"1", doesNotKnowItsState}, {"3", keepsItsAnswers}};
    for (const auto &failed : cases) {
        // Given a session that has just ended without a clear answer
        FailedSession start(failed.first, failed.second);

        // When the lock gives no clear answer later either
        // Then two retries follow, then the regular check, which fails too and starts a series of its own
        TEST_ASSERT_EQUAL_STRING("5 5 60 5 5", start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
    }
}

void test_the_status_is_asked_for_twice_more_after_a_boot_without_a_clear_answer() {
    // Given a bridge whose request at boot has just ended without an answer
    FailedSession start(STATUS_CHECK_INTERVAL_MIN);

    // When the lock stays out of reach, then that request is followed like any other session
    TEST_ASSERT_EQUAL_STRING("5 5 60 5 5", start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
}

void test_a_new_command_replaces_a_waiting_retry() {
    for (const char *command : {"1", "2", "3", "4", "5", "6"}) {
        for (uint32_t waitedMin : {3, 9}) { // in front of the first and of the second retry
            for (bool answers : {false, true}) {
                // Given a bridge that waits for a retry
                FailedSession start("3");
                TEST_ASSERT_EQUAL_STRING(waitedMin == 3 ? "" : "5",
                                         start.minutesBetweenSessions(waitedMin * MINUTE_MS).c_str());

                // When a new command runs
                if (answers)
                    answersAgain(start.board.lock);
                start.runSessionFor(command);
                if (answers && *command == '5') { // it has only asked for the state so far
                    start.board.runUntil([&] { return !start.board.wifi.enabled; });
                    start.waitForTheEnd();
                }

                // Then no retry of the old series is left: a clear answer ends it, and any other starts a new one
                const bool clear = answers && *command != '6'; // pair never gets an answer
                TEST_ASSERT_EQUAL_STRING(clear ? "60" : answers ? "5 60" : "5 5 60 5 5",
                                         start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
            }
        }
    }
}

void test_only_a_command_that_takes_the_place_of_a_retry_has_retries_of_its_own() {
    const struct {
        std::vector<std::pair<std::string, bool>> messages; // true: the broker had kept it
        const char *minutes;
    } cases[] = {
        {{{"1", false}}, "5 5 60 5 5"},
        {{{"3", false}}, "5 5 60 5 5"},
        {{{"5", false}}, "5 5 60 5 5"},
        {{{"5", false}, {"5", false}}, "5 5 60 5 5"}, // cancelled: a status request is left
        {{}, "5 60 5 5"},
        {{{"0", false}, {"", false}, {"x", false}}, "5 60 5 5"},
        {{{"4", true}}, "5 60 5 5"},
    };
    for (const auto &arriving : cases) {
        // Given a bridge that starts the first retry, and a lock that still does not answer
        FailedSession start("3");
        start.finish();
        start.board.clock.advance(5 * MINUTE_MS);

        // When these messages arrive in the last step before WiFi goes off
        start.run(SessionStart::STEPS, [&] {
            for (const auto &message : arriving.messages)
                start.board.mqtt.incoming.push_back({message.first, message.second});
        });
        start.waitForTheEnd();

        // Then the series goes on, or a command has started a new one
        TEST_ASSERT_EQUAL_STRING(arriving.minutes, start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
    }
}

void test_a_command_that_is_dropped_as_too_old_changes_no_retries() {
    for (bool answered : {true, false}) {
        // Given a last session with or without a clear answer, and then a "lock" that gets too old
        FailedSession start("1", answered ? answersAgain : outOfReach);
        start.board.bridge.onMqttMessage("3");
        start.board.clock.advance(61 * SECOND_MS);

        // When time passes
        const std::string minutes = start.minutesBetweenSessions(100 * MINUTE_MS);

        // Then the dropped command has started nothing, and has not touched the series that was waiting
        TEST_ASSERT_EQUAL_STRING(answered ? "60" : "5 5 60 5 5", minutes.c_str());
        TEST_ASSERT_EQUAL(1, start.log.count("event=command_dropped command=lock reason=too_old"));
    }
}

void test_interval_0_switches_the_retries_off_too() {
    for (const char *command : {"1", "2", "3", "4", "5", "6"}) {
        // Given a bridge with the interval 0, and a session without an answer
        FailedSession start(command, outOfReach, FakeSmartLock::STATUS_LOCKED, 0);

        // When a day passes, then the bridge never contacts the lock by itself
        TEST_ASSERT_EQUAL_STRING("", start.minutesBetweenSessions(23 * 60 * MINUTE_MS).c_str());
    }

    // And neither after a request at boot without an answer
    TEST_ASSERT_EQUAL_STRING("", FailedSession(0).minutesBetweenSessions(23 * 60 * MINUTE_MS).c_str());
}

void test_an_interval_of_5_minutes_keeps_checks_and_retries_apart() {
    // Given the shortest interval, and a session without an answer
    FailedSession start("3", outOfReach, FakeSmartLock::STATUS_LOCKED, 5);

    // When the lock answers again after four more sessions
    std::string minutes = start.minutesBetweenSessions(27 * MINUTE_MS);
    answersAgain(start.board.lock);
    minutes += " " + start.minutesBetweenSessions(12 * MINUTE_MS);

    // Then every session comes 5 minutes after the one before it
    TEST_ASSERT_EQUAL_STRING("5 5 5 5 5 5", minutes.c_str());

    // And the log tells two retries after each failure, and only checks after a clear answer
    std::string due;
    for (const LogCapture::Entry &entry : start.log.entries)
        for (const char *kind : {"retry", "check"})
            if (entry.line == std::string("level=info area=Command event=status_") + kind + "_due")
                due += std::string(due.empty() ? "" : " ") + kind;
    TEST_ASSERT_EQUAL_STRING("retry retry check retry retry check", due.c_str());
}

void test_the_retries_are_right_when_the_clock_wraps() {
    for (uint32_t minutesBefore : {2, 8}) { // in the first and in the second wait
        // Given a session without an answer that ends this long before the clock starts again at 0
        FailedSession start("3");
        start.board.clock.advance(UINT32_MAX - (minutesBefore * MINUTE_MS + 195 * SECOND_MS) - start.board.clock.millis());
        start.board.startedAt = start.board.clock.millis();
        start.finish(); // the check that is due now
        start.runSessionFor("3");

        // When the clock has wrapped, then the waits are as long as ever
        TEST_ASSERT_EQUAL_STRING("5 5 60 5 5", start.minutesBetweenSessions(100 * MINUTE_MS).c_str());
        TEST_ASSERT_LESS_THAN_UINT32(110 * MINUTE_MS, start.board.clock.millis());
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_lock_is_checked_60_minutes_after_the_end_of_any_session_with_a_clear_answer);
    RUN_TEST(test_a_command_that_arrives_before_wifi_goes_off_takes_the_place_of_a_check);
    RUN_TEST(test_a_toggle_that_takes_the_place_of_a_check_moves_nothing_before_a_clear_answer);
    RUN_TEST(test_what_arrives_together_before_wifi_goes_off_leaves_no_check_behind);
    RUN_TEST(test_a_command_that_the_broker_kept_does_not_take_the_place_of_a_check);
    RUN_TEST(test_a_check_waits_until_the_bridge_is_connected);
    RUN_TEST(test_a_check_waits_until_every_message_is_read);
    RUN_TEST(test_the_watchdog_is_fed_before_a_check_looks_for_commands);
    RUN_TEST(test_a_connection_that_ends_while_a_check_looks_for_commands_comes_back_first);
    RUN_TEST(test_the_interval_is_right_when_the_clock_wraps);
    RUN_TEST(test_an_interval_that_is_not_allowed_fails_the_build_with_a_clear_message);
    RUN_TEST(test_an_allowed_interval_and_no_interval_build);
    RUN_TEST(test_the_interval_is_60_minutes_by_default);
    RUN_TEST(test_the_interval_can_be_set_and_0_switches_the_checks_off);
    RUN_TEST(test_the_retries_after_a_failed_lock_only_ask_for_the_status);
    RUN_TEST(test_the_retries_after_a_failed_unlock_only_ask_for_the_status);
    RUN_TEST(test_the_retries_after_a_failed_open_only_ask_for_the_status);
    RUN_TEST(test_the_retries_after_a_failed_toggle_only_ask_for_the_status);
    RUN_TEST(test_a_toggle_that_takes_the_place_of_a_retry_moves_nothing_before_a_clear_answer);
    RUN_TEST(test_the_status_is_asked_for_twice_more_after_any_session_without_a_clear_answer);
    RUN_TEST(test_the_status_is_asked_for_twice_more_after_a_boot_without_a_clear_answer);
    RUN_TEST(test_a_new_command_replaces_a_waiting_retry);
    RUN_TEST(test_only_a_command_that_takes_the_place_of_a_retry_has_retries_of_its_own);
    RUN_TEST(test_a_command_that_is_dropped_as_too_old_changes_no_retries);
    RUN_TEST(test_interval_0_switches_the_retries_off_too);
    RUN_TEST(test_an_interval_of_5_minutes_keeps_checks_and_retries_apart);
    RUN_TEST(test_the_retries_are_right_when_the_clock_wraps);
    return UNITY_END();
}
