#ifndef PLATFORM_LOG_H
#define PLATFORM_LOG_H

#include <cstddef>
#include <functional>
#include <initializer_list>
#include <string>
#include <type_traits>

// One line per event: level=... area=... event=... name=value ...
// Callable from any task. Never pass a credential, at any level.
namespace Log {
// Trace is for raw lock data and stays on the serial port.
enum class Level { Error, Warning, Info, Debug, Trace };

// A named value. It refers to the caller's text and must not outlive the log call.
class Field {
public:
    template <typename Integer, typename = typename std::enable_if<std::is_integral<Integer>::value>::type>
    Field(const char *name, Integer value) : name(name), number(value) {}
    Field(const char *name, const char *value);
    Field(const char *name, const std::string &value);

    void appendTo(std::string &line) const;

private:
    const char *name;
    const char *text = nullptr; // null: the value is `number`
    size_t length = 0;
    long long number = 0;
};
using Fields = std::initializer_list<Field>;

// Gets every line, without a line ending, on the task that logs. It must not log.
// Install it before other tasks start.
using Sink = std::function<void(Level level, const std::string &line)>;
void setSink(Sink sink); // null: back to the serial console
void writeToConsole(Level level, const std::string &line); // the sink used by default

void error(const char *area, const char *event, Fields fields = {});
void warning(const char *area, const char *event, Fields fields = {});
void info(const char *area, const char *event, Fields fields = {});
void debug(const char *area, const char *event, Fields fields = {});
void trace(const char *area, const char *event, Fields fields = {});

// Decimal text of a number (the ESP32 toolchain has no std::to_string).
std::string decimal(long long value);
} // namespace Log

#endif // PLATFORM_LOG_H
