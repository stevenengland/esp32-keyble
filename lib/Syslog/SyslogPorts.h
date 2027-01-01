#ifndef SYSLOG_PORTS_H
#define SYSLOG_PORTS_H

#include <cstdint>
#include <string>

// What the syslog client needs from the network. lib/Esp32Syslog implements both for the board.

struct IpAddress {
    uint8_t octets[4]; // as written: 192.0.2.1 is {192, 0, 2, 1}
};

// One TCP connection to the receiver at a time. Every call returns within its time limit.
class SyslogConnection {
public:
    virtual ~SyslogConnection() = default;
    virtual bool open(const IpAddress &address, uint16_t port, uint32_t timeoutMs) = 0;
    // True when every byte was taken. The receiver may have read them all by then, and may have closed.
    virtual bool write(const std::string &data, uint32_t timeoutMs) = 0;
    // Closes the sending side. True when the receiver then closes too, without a reset. False also when
    // it had closed before.
    virtual bool waitForReceiverToClose(uint32_t timeoutMs) = 0;
    virtual void close() = 0; // ends every attempt, also one whose open() failed
};

// Looks up one host name at a time and never blocks.
class HostLookup {
public:
    enum class Result { Pending, Found, Failed };
    virtual ~HostLookup() = default;
    virtual void start(const std::string &name) = 0; // not while the last one is Pending
    virtual Result poll(IpAddress &address) = 0;     // sets the address only with Found
};

#endif // SYSLOG_PORTS_H
