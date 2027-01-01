#ifndef TEST_SUPPORT_FAKE_SYSLOG_NETWORK_H
#define TEST_SUPPORT_FAKE_SYSLOG_NETWORK_H

#include <functional>
#include <string>
#include <unity.h>
#include <vector>
#include "FakeClock.h"
#include "SyslogPorts.h"

// A syslog receiver that behaves as told and keeps what it read.
class FakeSyslogConnection : public SyslogConnection {
public:
    enum class Behavior { ReadsAndCloses, RefusesConnection, NeverAnswers, BreaksDuringWrite, ClosesFirst, NeverCloses };

    explicit FakeSyslogConnection(FakeClock &clock) : clock(clock) {}

    // BreaksDuringWrite: not every byte was taken. ClosesFirst: every byte was, but the receiver closed
    // or reset the connection before the bridge closed its side.
    Behavior behavior = Behavior::ReadsAndCloses;
    uint32_t stepMs = 0;                 // how long each step takes
    std::function<void()> duringWrite;   // what other tasks do meanwhile
    std::vector<std::string> batches;    // every batch that was written in full, oldest first
    std::vector<uint32_t> attemptTimes;  // clock reading of every open()
    IpAddress address = {{0, 0, 0, 0}};
    uint16_t port = 0;
    bool isOpen = false;

    bool open(const IpAddress &receiver, uint16_t receiverPort, uint32_t timeoutMs) override {
        attemptTimes.push_back(clock.millis());
        address = receiver;
        port = receiverPort;
        isOpen = true;
        if (behavior == Behavior::RefusesConnection)
            return false;
        return behavior == Behavior::NeverAnswers ? timeOut(timeoutMs) : takesOneStep(timeoutMs);
    }

    bool write(const std::string &data, uint32_t timeoutMs) override {
        if (duringWrite)
            duringWrite();
        if (behavior == Behavior::BreaksDuringWrite || !takesOneStep(timeoutMs))
            return false;
        batches.push_back(data);
        return true;
    }

    bool waitForReceiverToClose(uint32_t timeoutMs) override {
        if (behavior == Behavior::ClosesFirst)
            return false;
        return behavior == Behavior::NeverCloses ? timeOut(timeoutMs) : takesOneStep(timeoutMs);
    }

    void close() override { isOpen = false; }

    // The messages of one batch, taken apart by their octet counts.
    std::vector<std::string> messagesOf(size_t batch) const {
        std::vector<std::string> messages;
        const std::string &data = batches.at(batch);
        for (size_t at = 0; at < data.size();) {
            const size_t space = data.find(' ', at);
            TEST_ASSERT_TRUE_MESSAGE(space != std::string::npos && space > at, "no octet count");
            const size_t length = std::stoul(data.substr(at, space - at));
            TEST_ASSERT_TRUE_MESSAGE(space + 1 + length <= data.size(), "octet count beyond the batch");
            messages.push_back(data.substr(space + 1, length));
            at = space + 1 + length;
        }
        return messages;
    }

    // The log lines of one batch, without the syslog header.
    std::vector<std::string> linesOf(size_t batch) const {
        std::vector<std::string> lines = messagesOf(batch);
        const std::string headerEnd = " - - - ";
        for (std::string &line : lines)
            line = line.substr(line.find(headerEnd) + headerEnd.size());
        return lines;
    }

private:
    bool timeOut(uint32_t timeoutMs) {
        clock.advance(timeoutMs);
        return false;
    }

    bool takesOneStep(uint32_t timeoutMs) {
        if (stepMs > timeoutMs)
            return timeOut(timeoutMs);
        clock.advance(stepMs);
        return true;
    }

    FakeClock &clock;
};

// A resolver whose answer the test gives.
class FakeHostLookup : public HostLookup {
public:
    std::vector<std::string> started; // every name that was asked for, oldest first
    int startedWhileRunning = 0;
    bool refusesStart = false; // the network task has no room: the lookup fails at once

    void start(const std::string &name) override {
        if (!started.empty() && result == Result::Pending)
            startedWhileRunning++;
        started.push_back(name);
        result = refusesStart ? Result::Failed : Result::Pending;
    }

    Result poll(IpAddress &answer) override {
        if (result == Result::Found)
            answer = address;
        return result;
    }

    void answerWith(const IpAddress &found) {
        address = found;
        result = Result::Found;
    }
    void fail() { result = Result::Failed; }

private:
    Result result = Result::Pending;
    IpAddress address = {{0, 0, 0, 0}};
};

#endif // TEST_SUPPORT_FAKE_SYSLOG_NETWORK_H
