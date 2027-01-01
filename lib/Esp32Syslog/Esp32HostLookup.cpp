#include "Esp32HostLookup.h"

#include <string.h>
#include <lwip/tcpip.h>

void Esp32HostLookup::start(const std::string &hostName) {
    name = hostName;
    result = Result::Pending;
    // 0: when the queue of the network task is full, this fails at once. With 1 it would wait without a limit.
    if (tcpip_callback_with_block(&Esp32HostLookup::ask, this, 0) != ERR_OK)
        result = Result::Failed;
}

HostLookup::Result Esp32HostLookup::poll(IpAddress &address) {
    const Result current = result;
    if (current == Result::Found)
        address = found;
    return current;
}

void Esp32HostLookup::ask(void *self) {
    auto *lookup = static_cast<Esp32HostLookup *>(self);
    ip_addr_t answer;
    const err_t state = dns_gethostbyname_addrtype(lookup->name.c_str(), &answer, &Esp32HostLookup::onAnswer, self,
                                                   LWIP_DNS_ADDRTYPE_IPV4);
    if (state != ERR_INPROGRESS) // answered at once
        lookup->finish(state == ERR_OK ? &answer : nullptr);
}

void Esp32HostLookup::onAnswer(const char *, const ip_addr_t *answer, void *self) {
    static_cast<Esp32HostLookup *>(self)->finish(answer);
}

void Esp32HostLookup::finish(const ip_addr_t *answer) {
    if (answer) // an IPv4 address is kept in network byte order, which is the order it is written in
        memcpy(found.octets, &ip_2_ip4(answer)->addr, sizeof(found.octets));
    result = answer ? Result::Found : Result::Failed;
}
