#ifndef PLATFORM_LOG_H
#define PLATFORM_LOG_H

#include <functional>
#include <string>

// Serial-style text log. On the board it goes to Serial; tests can capture it.
namespace Log {
using Sink = std::function<void(const std::string &)>;

void setSink(Sink sink);
void print(const std::string &text);
void line(const std::string &text); // like Serial.println: appends "\r\n"

// Decimal text of a number (the ESP32 toolchain has no std::to_string).
std::string decimal(long long value);
} // namespace Log

#endif // PLATFORM_LOG_H
