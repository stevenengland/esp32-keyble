#include "Log.h"

#include <stdio.h>

#ifdef ARDUINO
#include <Arduino.h>
#endif

namespace {
void writeToConsole(const std::string &text) {
#ifdef ARDUINO
    Serial.print(text.c_str());
#else
    fwrite(text.data(), 1, text.size(), stdout);
#endif
}

Log::Sink &sink() {
    static Log::Sink current = writeToConsole;
    return current;
}
} // namespace

void Log::setSink(Sink newSink) {
    sink() = newSink ? newSink : Sink(writeToConsole);
}

void Log::print(const std::string &text) {
    sink()(text);
}

void Log::line(const std::string &text) {
    sink()(text + "\r\n");
}

std::string Log::decimal(long long value) {
    char text[24];
    snprintf(text, sizeof(text), "%lld", value);
    return text;
}
