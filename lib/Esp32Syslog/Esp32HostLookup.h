#ifndef ESP32_HOST_LOOKUP_H
#define ESP32_HOST_LOOKUP_H

#include <atomic>
#include <lwip/dns.h>
#include "SyslogPorts.h"

// HostLookup on lwIP's resolver, which runs on the network task. The answer can
// come after about 21 s, so the object must live as long as the board runs.
class Esp32HostLookup : public HostLookup {
public:
    void start(const std::string &name) override;
    Result poll(IpAddress &address) override;

private:
    // Both run on the network task.
    static void ask(void *self);
    static void onAnswer(const char *name, const ip_addr_t *answer, void *self);
    void finish(const ip_addr_t *answer); // null: no address

    std::string name;
    IpAddress found;
    std::atomic<Result> result{Result::Failed}; // written last, so `found` is complete with Found
};

#endif // ESP32_HOST_LOOKUP_H
