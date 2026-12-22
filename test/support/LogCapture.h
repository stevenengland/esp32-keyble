#ifndef TEST_SUPPORT_LOG_CAPTURE_H
#define TEST_SUPPORT_LOG_CAPTURE_H

#include <string>
#include <vector>
#include "Log.h"

// Records every log line while it exists.
class LogCapture {
public:
    struct Entry {
        Log::Level level;
        std::string line;
    };
    std::vector<Entry> entries;

    LogCapture() {
        Log::setSink([this](Log::Level level, const std::string &line) { entries.push_back({level, line}); });
    }
    ~LogCapture() {
        Log::setSink([](Log::Level, const std::string &) {});
    }
    LogCapture(const LogCapture &) = delete;
    LogCapture &operator=(const LogCapture &) = delete;

    // How many lines hold this text.
    int count(const std::string &fragment) const {
        int lines = 0;
        for (const Entry &entry : entries)
            if (entry.line.find(fragment) != std::string::npos)
                lines++;
        return lines;
    }

    bool contains(const std::string &fragment) const { return count(fragment) > 0; }
};

#endif // TEST_SUPPORT_LOG_CAPTURE_H
