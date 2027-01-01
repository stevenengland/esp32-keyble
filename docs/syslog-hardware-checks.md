# Syslog hardware checks

Measurements the syslog work depends on, taken on the board before that code was
written, and checks of the finished client. The pass rules of the measurements
were fixed before measuring.

## Setup

- PlatformIO platform `espressif32@3.5.0`, Arduino core `3.10006.210326` (1.0.6),
  NimBLE-Arduino 1.4.3, partitions of this repository, ESP32 dev board.
- Firmware base: `master` at `9374e9c`.
- Restart memory, name lookup and TLS error text were measured with a small probe
  firmware that holds no lock code. So was the delivery time.
- The heap was measured with a copy of the bridge that can only request the
  status: the lock commands were removed from the code, MQTT messages were
  ignored, and the lock address and keys were dummies.
- For delivery and heap, a plain TCP listener and a local test broker (TLS, one
  self-signed certificate) ran on a PC on the same WiFi network as the board.
- None of the test firmware is part of the repository.

## Results

| Check | Verdict | Consequence |
|---|---|---|
| Free heap with MQTT over TLS and a second connection | Pass | 8 KB buffer and 4 KB batches |
| Duration of one delivery, and the receiver's close | Pass | Time split below |
| Name lookup | Pass | Host names can be supported |
| Memory contents after restart, crash and watchdog reset | Pass | Unsent lines can survive these resets |
| TLS error text after a failed MQTT connect | Pass | The MQTT failure line can carry it, under the rule below |

## Heap

**Pass rule:** 4 KB batches and an 8 KB buffer when, in every sample, the second
connection opens, the largest free block with both open is at least 8192 bytes,
and the lowest free heap over the sessions is at least 20480 bytes. Otherwise
1 KB batches and a 4 KB buffer.

**Result: pass.** The second connection opened every time, the largest free
block with both open was 80320 bytes, and the lowest free heap over full status
sessions with the lock connected was 100632 bytes. The buffer stays at 8 KB and
the batches at 4 KB.

### With the finished client

Boot and eleven status requests, 12 sessions in a row, each followed by a
delivery, with MQTT over TLS and a receiver on another machine. The earlier
figures were taken before the client was written, and without a lock connection.
All values are bytes.

| Value | Earlier | Finished client |
|---|---|---|
| Lowest free heap since boot | 108400 | 100632 |
| Largest free block during a delivery, lowest | 80320 | 80320 |
| Free heap during a delivery, lowest | 126496 | 125772 |

The lowest free heap since boot after each session was 110300, 106004, 103828,
102020, 102020, 101724, 101724, 101724, 100632, 100632, 100632 and 100632. It
fell mostly in the first four sessions, had two more small steps, and did not
fall from the ninth session to the twelfth. Twelve sessions do not rule out
further small steps. The measured firmware also carried the search for
credentials, which uses some memory itself.

### Samples taken before the client was written

The planned 8 KB buffer was already reserved. A sample was taken each time MQTT
over TLS had connected: alone, then with a 4 KB batch allocated and written over
a second TCP connection. All values are bytes.

| Sample | Free, TLS alone | Largest free block, TLS alone | Free, with second connection | Largest free block with both | Lowest free since boot |
|---|---|---|---|---|---|
| after boot | 139508 | 80320 | 126496 | 80320 | 123696 |
| after the first status session, lock not found | 151224 | 80320 | 138212 | 80320 | 114972 |
| after the second status session, lock not found | 151036 | 80320 | 138232 | 80320 | 108400 |

The lowest value fell with each session, while the free heap between sessions
held at about 151000. Two sessions are too few to say whether it keeps falling.
The test broker presents one self-signed certificate; a broker with a longer
certificate chain can need more memory during the handshake.

```cpp
#include <esp_heap_caps.h>

ESP.getFreeHeap();
heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
ESP.getMinFreeHeap(); // lowest since boot
```

## Delivery time

**Pass rule:** every run completes with the receiver's close seen, and the worst
total is at most 1000 ms. **Result:** 130 of 130 runs completed, the listener
received every batch in full, and the worst total was 215 ms.

One run is: connect, write the batch, close the sending side, wait until the
receiver closes. All values are milliseconds as minimum / median / maximum.

| Batch | Condition | Runs | Connect | Write | Wait for close | Total |
|---|---|---|---|---|---|---|
| 4 KB | WiFi settled | 30 | 11.8 / 13.5 / 91.6 | 1.5 / 3.2 / 4.9 | 5.8 / 9.2 / 24.5 | 23.0 / 26.8 / 111.7 |
| 4 KB | first thing after WiFi off and on | 5 | 36.5 / 124.7 / 160.2 | 1.7 / 4.7 / 5.5 | 7.6 / 10.3 / 15.0 | 49.1 / 142.1 / 175.4 |
| 4 KB | MQTT over TLS connected | 30 | 12.1 / 13.7 / 21.2 | 1.6 / 4.1 / 5.0 | 6.3 / 9.3 / 14.4 | 24.2 / 27.0 / 34.9 |
| 1 KB | WiFi settled | 30 | 11.7 / 13.8 / 21.9 | 1.3 / 3.3 / 4.0 | 6.1 / 10.0 / 18.7 | 22.1 / 26.4 / 40.8 |
| 1 KB | first thing after WiFi off and on | 5 | 44.8 / 164.7 / 201.3 | 2.6 / 3.6 / 3.9 | 8.2 / 9.7 / 19.0 | 57.0 / 178.6 / 215.1 |
| 1 KB | MQTT over TLS connected | 30 | 10.2 / 14.5 / 19.7 | 1.3 / 2.1 / 4.3 | 6.4 / 10.1 / 20.6 | 21.3 / 27.9 / 37.8 |

**Time split within the 2 seconds:** one deadline of 2000 ms for the whole
attempt. The connect is capped at 1000 ms (the larger of 1000 ms and four times
the worst measured connect, never above 1500 ms). Writing and waiting for the
close share whatever remains. A close in the last 50 ms does not count: the wait
for a late reset would not fit any more.

These times are for a receiver on the same network.

With the finished client and a receiver behind a router, 13 of 14 deliveries
were confirmed by the receiver's close. For those, in milliseconds as minimum /
median / maximum: connect 11 / 12 / 13, write 2 / 2 / 3, wait for the close
58 / 62 / 83 (with the 50 ms wait for a late reset), total 76 / 81 / 101. One
delivery was not confirmed within 2000 ms. Its batch was sent again after the
next session and confirmed then.

### Calls that work

Use the standard socket names from `<lwip/sockets.h>`: `socket`, `fcntl`,
`connect`, `select`, `getsockopt`, `send`, `shutdown`, `recv`, `close`.

Do not use `lwip_close()` and its raw siblings. With them a closed socket was not
given back: after 10 deliveries `socket()` failed (the core allows 10 sockets)
and stayed failing until a restart.

```cpp
int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
if (connect(fd, (sockaddr *)&address, sizeof(address)) != 0 && errno != EINPROGRESS)
  fail();
// select() for writable, then getsockopt(fd, SOL_SOCKET, SO_ERROR, ...) must give 0
// send() until everything is written; on EAGAIN, select() for writable
shutdown(fd, SHUT_WR);
// select() for readable, then recv() until it returns 0: the receiver has closed
close(fd);
```

Free heap fell by about 5 KB during the first series of deliveries after a boot,
and each later series changed it by less than 300 bytes.

## Name lookup

**Pass rule:** a good name resolves, an unknown name ends as a failure, and a
server that does not answer never stalls the loop (longest gap under 100 ms) and
ends or can be abandoned.

The lookup was handed to the network task; the loop only polled a flag. Each case
ran three times with a name not looked up before.

| Case | Result | Time to answer | Longest loop gap |
|---|---|---|---|
| Good name | address | 60, 55, 257 ms | 1.3 ms |
| Unknown name (`.invalid`) | failure | 9, 12, 11 ms | 1.7 ms |
| Server that does not answer | failure | 20.4, 20.9, 20.9 s | 1.6 ms |

The call always returned `ERR_INPROGRESS`, and handing it over took under 0.1 ms.
The probe checked only that an address came back, not its value. It handed the
lookup over with a call that waits while the queue of the network task is full;
that case did not occur and was not measured. The client and the code below use
the call that fails instead of waiting.

For the silent server, all three server entries were set on the board to the
board's own address, so that no answer can arrive. Runs in which the chosen
address turned out to be answered were discarded.

A silent server is only reported after about 21 seconds. Code that gives up after
5 seconds must keep the callback's context alive, because the callback still
arrives later.

```cpp
#include <lwip/dns.h>
#include <lwip/tcpip.h>

// runs on the network task
static void startLookup(void *arg)
{
  Lookup *l = (Lookup *)arg;
  err_t result = dns_gethostbyname(l->name, &l->address, onLookupAnswer, l);
  if (result != ERR_INPROGRESS)
    finish(l, result == ERR_OK); // answered at once
}

// onLookupAnswer(const char *name, const ip_addr_t *address, void *arg):
// a null address means failure. Otherwise copy *address into the context before
// setting the done flag: after ERR_INPROGRESS the answer arrives only here,
// l->address is not filled, and the pointer must not be kept.

// From the loop, then poll. 0: do not wait when the queue of the network task is full.
if (tcpip_callback_with_block(startLookup, &lookup, 0) != ERR_OK)
  finish(&lookup, false); // not handed over, no callback will come
```

## Restart memory

**Pass rule:** all 8192 bytes unchanged in every run of all three reset kinds.

An 8 KB block marked `__NOINIT_ATTR` was filled with a pattern, the reset was
triggered, and the block was compared after the next start, after Bluetooth had
been initialised once and WiFi joined.

| Trigger | Runs | Reset reason reported | Bytes unchanged |
|---|---|---|---|
| `ESP.restart()`, WiFi off | 3 | `ESP_RST_SW` | 8192 in every run |
| `ESP.restart()`, WiFi on | 3 | `ESP_RST_SW` | 8192 in every run |
| `abort()`, WiFi off | 3 | `ESP_RST_PANIC` | 8192 in every run |
| write to address 0, WiFi off | 3 | `ESP_RST_PANIC` | 8192 in every run |
| task watchdog, WiFi off | 3 | `ESP_RST_TASK_WDT` | 8192 in every run |

```cpp
#include <esp_attr.h>
#include <esp_system.h> // esp_reset_reason()

static __NOINIT_ATTR uint8_t block[8192];
```

### Reset through the USB serial adapter (EN line)

Measured three times: the chip reports `ESP_RST_POWERON`, and the content is
lost (22 to 36 of 8192 bytes matched, which is chance). Opening the serial port
with DTR and RTS deasserted did not reset the board.

## TLS error text

**Pass rule:** after a failed `PubSubClient::connect`, `lastError()` returns the
same negative mbedTLS code and text as after a failed direct TLS connect.

The failed handshakes ran against a server on the board that answers in plain
text. The successful connect used an MQTT broker over TLS.

| After | `lastError()` |
|---|---|
| connect to a closed port | `-1`, no meaningful text |
| failed handshake, direct | `-29184` (`MBEDTLS_ERR_SSL_INVALID_RECORD`), with its text |
| failed handshake through `PubSubClient`, `state()` -2 | the same code and text |
| successful connect | a positive number (the socket), with text of an unrelated error |

**Rule for using the text:** only when `state()` is -2 and the code is negative
and not `-1`. A successful connect does not clear the value.

Network codes, -0x42 to -0x52 (-66 to -82), pass this rule but have no text: the
core is built without `MBEDTLS_NET_C`, so `mbedtls_strerror` gives only
`UNKNOWN ERROR CODE` with the number in hex. A connection that is reset or lost
during the handshake can end with such a code, so the failure line must carry the
code and not rely on the text. The core printed this for -76 and -78 on an
already open connection; a handshake ending that way was not measured.

```cpp
WiFiClientSecure secure;
secure.setInsecure();
secure.setHandshakeTimeout(5); // seconds; the default is 120, and a timeout gives -1

char text[128] = "";
int code = secure.lastError(text, sizeof(text));
```

## Delivery by the finished client

The finished client was checked on the board with the lock in range.

### How

- The test firmware was a throwaway copy of the bridge that ignores all MQTT
  messages and has the calls that open, unlock, lock and toggle removed. Only the
  status was requested, over USB.
- It searched every line above `trace`, and every message it sent or would have
  sent, for the WiFi password, the MQTT user and password and both lock keys, as
  they are and as the log escapes them.
- Without a connection: the messages were built and printed, not sent.
- With a receiver on the board itself, at `localhost`, which takes one connection
  at a time and misbehaves on some of them.
- With a documentation address that does not answer.
- With a stand-in on the board for a receiver that closes and then resets.
- With a receiver on another machine. Every batch was searched for the
  credentials before it was sent, and nothing would have been sent after a find.

### Credentials and raw lock data

Nothing was found, in a normal run (140 lines checked) and in a run with a lock
that does not exist, a broker without TLS and a WiFi network that does not exist
(40 lines checked). All five credentials were searched; none was empty or too
short to search.

### Receiver on the board

| Case | Expected | Seen |
|---|---|---|
| Receiver starts after the first failure | `delivery_failed`, later `delivery_restored`, no line lost | as expected, `reason=connect_failed`, the first line received has `seq=1` |
| Lines of the status sessions, also those written without WiFi | the same as on serial, complete, in order, with their levels | 115 of 115 lines at info and above, no number missing |
| Receiver reads and closes | confirmed | confirmed every time |
| Receiver resets the connection at once, or after a while without reading | not confirmed, sent again | as expected |
| Receiver never reads, or reads and never closes | not confirmed after 2 seconds, sent again | as expected; a status request afterwards completed |
| Three tries without a close | batch dropped, one `lines_dropped` | as expected, although the receiver had read the lines |

Address that does not answer: every attempt ended with `reason=connect_failed`
after 1001 ms, and the status requests completed. A name with a well-known public
address was looked up correctly, and a name under `.invalid` failed.

- Longest attempt: 2001 ms, the 2000 ms limit and 1 ms of measurement.
- Confirmed deliveries took 59 / 61 / 418 ms (minimum / median / maximum). This
  includes 50 ms of waiting for a late reset, and for the large batches the time
  the receiver on the board needed to print them.
- A task with a 2 KB stack logged the longest line without a crash, with 1076
  bytes of stack to spare (1008 in the lowest run).

### Receiver on another machine

This receiver was behind a router. All 163 lines at info and above arrived and
were confirmed, the same text in the same order as on serial, with no number
missing. The credential search found nothing (840 lines checked). The 14 lines
of the one unconfirmed delivery were sent twice, so a receiver can hold them
twice, with the same `seq` and `uptime`.

What the receiver stored was compared afterwards: all 163 lines, 135 at info and
28 at warning, none missing, only `seq` 76 to 89 twice, and severity and
structure right on all 177 stored lines, with no credential in them.

It stored 10 of those 14 lines at once and the other 4 about 3 seconds later. The
likely cause is one lost packet: lwIP in this core first sends again after 3000 ms
(`CONFIG_LWIP_TCP_RTO_TIME` in the core's `sdkconfig.h`, compiled into the
library), longer than the 2000 ms of an attempt. The code stays as it is: the
result is a repeated batch, not a loss.

### The receiver's close after the review

The board's sockets cannot send a close and then a reset, so this receiver was not
another machine but a stand-in built on lwIP's raw API, on the network task. The
connection class was the unchanged one. In the reset cases the stand-in took
nothing (closed receive window), closed 20 ms after accepting and reset a set time
after its close. So the client's lines and its close were still on their way when
the reset arrived. Each case ran with one line of 120 bytes and with a batch of 34
lines (4080 bytes).

| Receiver | Attempts per size | Confirmed, 120 bytes | Confirmed, 4080 bytes | Time, ms |
|---|---|---|---|---|
| Resets 1 ms after its close | 20 | 0 | 0 | 73 to 75 |
| Resets 10 ms after its close | 20 | 0 | 0 | 73 to 76 |
| Resets 30 ms after its close | 20 | 0 | 0 | 72 to 76 |
| Reads to the end and closes | 20 | 20 | 20 | 55 to 59 |
| Never closes | 3 | 0 | 0 | 2000 to 2002 |

With the connection class from before the change, the resets after 10 and 30 ms
went unseen: confirmed 20 of 20 times in each case and size. After 1 ms it still
saw them.

A reset that arrives after the receiver has acknowledged the client's close is not
seen: lwIP then holds the connection in `TIME_WAIT`, which ignores a reset. A
stand-in that read the lines first and closed after them was confirmed every time
(10 of 10 at each size), and had no connection left to send a reset from.

The other runs were repeated with the final code:

- Receiver on the board, four status sessions: 128 lines at info and above, the
  same text and order as on serial, no number missing. Every connection that was
  read and closed was confirmed, the others were not, and one batch was dropped
  after three tries, with `lines_dropped`. 20 deliveries started while the bridge
  was idle. Longest attempt 2001 ms, 1076 bytes of stack to spare.
- Without a connection, boot and two status sessions: nothing found in 200 lines.
- Lowest free heap since boot: 96152 bytes with the receiver on the board (95900
  before the change), 104624 bytes without a connection (104312).

### What the board showed and the native tests could not

- No close was believed at first. When `recv()` returns 0, lwIP keeps `ENOTCONN`
  as the socket's error, and `SO_ERROR` reports a kept error before the state of
  the connection. The client no longer asks `SO_ERROR` at this point.
- A review found afterwards that a reset right behind a close was lost: once
  `recv()` has reached the end of the stream, lwIP closes the connection in full
  and drops its error callback. The client now waits 50 ms before each read, not
  after the last one, so that `recv()` itself reports the reset. The results in
  the sections before "The receiver's close after the review" were measured before
  this change.
- A socket of the board's own stack that closes with unread data ends with a
  normal close, not a reset, so the client takes it as read. The two peers that
  close without reading therefore reset the connection here, as a receiver on
  another system does. A receiver that closes normally without having read is
  not something the bridge can see.

## Restarts with the finished client

The finished client of pull request #38 was checked on the board with the lock
in range: it keeps unsent lines over a software restart, a crash and a watchdog
reset.

### How

- The test firmware was a throwaway copy of the bridge as under "Delivery by the
  finished client": MQTT messages ignored, the calls that open, unlock, lock and
  toggle removed, and a receiver on the board itself, at `localhost`.
- The firmware provoked the resets itself, with WiFi joined, nine in all, the
  three kinds in turn: `ESP.restart()`, `abort()`, and a loop that only the task
  watchdog ends. The serial adapter's reset started the run and provoked none of
  the nine.
- Before each reset the receiver counted as unreachable and three lines were
  logged. With the line that reports the failed delivery, four lines were
  waiting.
- What the receiver got was compared with the serial output, and every line was
  searched for the five credentials.

### Results

| Reset | Runs | Reason reported at the next start | Lines waiting, all runs | Arrived after the next start |
|---|---|---|---|---|
| Software restart | 3 | `software_restart` | 12 | 12 |
| Crash | 3 | `crash` | 12 | 12 |
| Task watchdog | 3 | `task_watchdog` | 12 | 12 |

- After every reset the four waiting lines arrived first, in order, then the
  start line with the reason. `seq` went on, and `uptime` started again.
- Whole run: 206 lines at info and above on serial, 202 of them arrived, `seq` 1
  to 202, none missing, none twice, same text and order as on serial. The other
  4 were left waiting on purpose at the end.
- Then a reset through the serial adapter, which the chip reports as power-on:
  none of the 4 waiting lines arrived, and the first line was the start line with
  `seq` 1. 16 lines, none missing.
- All five credentials were searched and none was found, in at least 700 lines
  over both runs.
- A task with a 2 KB stack logged the longest line with at least 1056 bytes of
  stack to spare.
- Adding a line to the buffer took 23 µs on average and 133 µs at most, over the
  51 lines of the last start. The most can include an interruption by another
  task.

## Not measured

- A real power cut.
- A brownout, and the watchdogs other than the task watchdog.
- A crash in the middle of writing a line into the buffer. Native tests build
  the states it can leave.
- That a power-on drops the old lines by rule: on the board a power-on also
  destroys the memory. Native tests cover the buffer's side; that the firmware
  asks for it is covered by review only.
- A batch that stays unconfirmed over a restart. No batch was written without a
  close in this check; native tests cover it.
- The lowest free heap since the client keeps lines over restarts. The figures
  under "Heap" were taken before.
- Lines kept over a restart and then delivered to a receiver on another machine.
- Delivery to a receiver that reads slowly.
- A close with a reset behind it from a receiver on another machine.
- A command that arrives over MQTT during a delivery: the board checks publish
  to no command topic. Native tests cover it.
