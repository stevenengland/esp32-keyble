#include "Log.h"

#include <cstring>
#include <stdio.h>

#ifdef ARDUINO
#include <Arduino.h>
#endif

namespace {
// One write per line, so that lines from different tasks do not run into each other.
void writeToConsole(Log::Level, const std::string &line) {
    const std::string text = line + "\r\n";
#ifdef ARDUINO
    Serial.write(reinterpret_cast<const uint8_t *>(text.data()), text.size());
#else
    fwrite(text.data(), 1, text.size(), stdout);
#endif
}

Log::Sink &sink() {
    static Log::Sink current = writeToConsole;
    return current;
}

const char *levelName(Log::Level level) {
    static const char *const NAMES[] = {"error", "warning", "info", "debug", "trace"};
    return NAMES[static_cast<int>(level)];
}

// By hand: snprintf needs more stack than the smallest task that logs can spare.
void appendDecimal(std::string &text, long long value) {
    unsigned long long magnitude = value < 0 ? 0ULL - static_cast<unsigned long long>(value) : value;
    char digits[20];
    size_t first = sizeof(digits);
    do {
        digits[--first] = static_cast<char>('0' + magnitude % 10);
        magnitude /= 10;
    } while (magnitude != 0);
    if (value < 0)
        text += '-';
    text.append(digits + first, sizeof(digits) - first);
}

bool isPlain(unsigned char byte) {
    return byte >= 0x21 && byte <= 0x7E && byte != '"' && byte != '=' && byte != '\\';
}

bool needsQuotes(const char *text, size_t length) {
    for (size_t i = 0; i < length; i++)
        if (!isPlain(static_cast<unsigned char>(text[i])))
            return true;
    return length == 0;
}

// Escaped as in a JSON string, byte by byte.
void appendEscaped(std::string &line, unsigned char byte) {
    static const char HEX_DIGITS[] = "0123456789ABCDEF";
    if (byte == '"' || byte == '\\') {
        line += '\\';
        line += static_cast<char>(byte);
    } else if (byte == '\n') {
        line += "\\n";
    } else if (byte == '\r') {
        line += "\\r";
    } else if (byte == '\t') {
        line += "\\t";
    } else if (byte < 0x20 || byte > 0x7E) {
        line += "\\u00";
        line += HEX_DIGITS[byte >> 4];
        line += HEX_DIGITS[byte & 0x0F];
    } else {
        line += static_cast<char>(byte);
    }
}

void appendText(std::string &line, const char *text, size_t length) {
    if (!needsQuotes(text, length)) {
        line.append(text, length);
        return;
    }
    line += '"';
    for (size_t i = 0; i < length; i++)
        appendEscaped(line, static_cast<unsigned char>(text[i]));
    line += '"';
}

void write(Log::Level level, const char *area, const char *event, Log::Fields fields) {
    std::string line;
    line.reserve(128);
    line += "level=";
    line += levelName(level);
    line += " area=";
    line += area;
    line += " event=";
    line += event;
    for (const Log::Field &field : fields)
        field.appendTo(line);
    sink()(level, line);
}
} // namespace

Log::Field::Field(const char *name, const char *value) : name(name), text(value), length(strlen(value)) {}

Log::Field::Field(const char *name, const std::string &value) : name(name), text(value.data()), length(value.size()) {}

void Log::Field::appendTo(std::string &line) const {
    line += ' ';
    line += name;
    line += '=';
    if (text)
        appendText(line, text, length);
    else
        appendDecimal(line, number);
}

void Log::setSink(Sink newSink) {
    sink() = newSink ? newSink : Sink(writeToConsole);
}

void Log::error(const char *area, const char *event, Fields fields) {
    write(Level::Error, area, event, fields);
}

void Log::warning(const char *area, const char *event, Fields fields) {
    write(Level::Warning, area, event, fields);
}

void Log::info(const char *area, const char *event, Fields fields) {
    write(Level::Info, area, event, fields);
}

void Log::debug(const char *area, const char *event, Fields fields) {
    write(Level::Debug, area, event, fields);
}

void Log::trace(const char *area, const char *event, Fields fields) {
    write(Level::Trace, area, event, fields);
}

void Log::print(const std::string &text) {
    sink()(Level::Info, text);
}

void Log::line(const std::string &text) {
    sink()(Level::Info, text);
}

std::string Log::decimal(long long value) {
    std::string text;
    appendDecimal(text, value);
    return text;
}
