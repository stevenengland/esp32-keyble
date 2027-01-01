#include "Esp32SyslogConnection.h"

#include <Arduino.h>
#include <errno.h>
#include <string.h>
#include <lwip/sockets.h>
#include "ReceiverClose.h"

namespace {
// How long each read is held back, for a reset that comes right behind a close.
const uint32_t LATE_RESET_WAIT_MS = 50;

enum class Ready { ToRead, ToWrite };

uint32_t leftUntil(uint32_t deadline) {
    const int32_t left = static_cast<int32_t>(deadline - millis());
    return left > 0 ? left : 0;
}

bool waitUntil(Ready what, int fd, uint32_t deadline) {
    const uint32_t left = leftUntil(deadline);
    if (left == 0)
        return false;
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd, &set);
    timeval limit;
    limit.tv_sec = left / 1000;
    limit.tv_usec = (left % 1000) * 1000;
    return select(fd + 1, what == Ready::ToRead ? &set : nullptr, what == Ready::ToWrite ? &set : nullptr, nullptr,
                  &limit) > 0;
}

bool wouldBlock() {
    return errno == EAGAIN || errno == EWOULDBLOCK;
}

// Reads and clears the socket's error; -1 when it cannot be read.
int takeError(int fd) {
    int error = 0;
    socklen_t size = sizeof(error);
    return getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &size) == 0 ? error : -1;
}
} // namespace

bool Esp32SyslogConnection::open(const IpAddress &address, uint16_t port, uint32_t timeoutMs) {
    const uint32_t deadline = millis() + timeoutMs;
    fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd < 0)
        return false;
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    sockaddr_in receiver;
    memset(&receiver, 0, sizeof(receiver));
    receiver.sin_family = AF_INET;
    receiver.sin_port = htons(port);
    memcpy(&receiver.sin_addr.s_addr, address.octets, sizeof(address.octets));
    if (connect(fd, reinterpret_cast<sockaddr *>(&receiver), sizeof(receiver)) != 0 && errno != EINPROGRESS)
        return false;
    return waitUntil(Ready::ToWrite, fd, deadline) && takeError(fd) == 0;
}

bool Esp32SyslogConnection::write(const std::string &data, uint32_t timeoutMs) {
    const uint32_t deadline = millis() + timeoutMs;
    size_t sent = 0;
    while (sent < data.size()) {
        const int count = send(fd, data.data() + sent, data.size() - sent, 0);
        if (count > 0)
            sent += count;
        else if (!wouldBlock() || !waitUntil(Ready::ToWrite, fd, deadline))
            return false;
    }
    char unused;
    const int count = recv(fd, &unused, sizeof(unused), 0);
    return count > 0 || (count < 0 && wouldBlock()); // 0: the receiver has closed already
}

bool Esp32SyslogConnection::waitForReceiverToClose(uint32_t timeoutMs) {
    const uint32_t deadline = millis() + timeoutMs;
    if (shutdown(fd, SHUT_WR) != 0)
        return false;
    return closesWithoutReset(
        [this, deadline] { return waitUntil(Ready::ToRead, fd, deadline); },
        [deadline] {
            const uint32_t left = leftUntil(deadline);
            delay(left < LATE_RESET_WAIT_MS ? left : LATE_RESET_WAIT_MS);
        },
        [this] {
            char unused[64];
            const int count = recv(fd, unused, sizeof(unused), 0);
            if (count > 0)
                return Received::Data;
            if (count == 0)
                return Received::EndOfStream;
            return wouldBlock() ? Received::Nothing : Received::Failure;
        });
}

void Esp32SyslogConnection::close() {
    if (fd >= 0)
        ::close(fd);
    fd = -1;
}
