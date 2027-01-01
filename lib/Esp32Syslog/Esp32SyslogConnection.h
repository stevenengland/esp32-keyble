#ifndef ESP32_SYSLOG_CONNECTION_H
#define ESP32_SYSLOG_CONNECTION_H

#include "SyslogPorts.h"

// SyslogConnection on lwIP sockets.
class Esp32SyslogConnection : public SyslogConnection {
public:
    bool open(const IpAddress &address, uint16_t port, uint32_t timeoutMs) override;
    bool write(const std::string &data, uint32_t timeoutMs) override;
    bool waitForReceiverToClose(uint32_t timeoutMs) override;
    void close() override;

private:
    int fd = -1;
};

#endif // ESP32_SYSLOG_CONNECTION_H
