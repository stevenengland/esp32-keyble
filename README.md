# esp32-keyble
ESP32 MQTT bridge for the eQ-3 eqiva Bluetooth Smart Lock (KeyBLE)
working, with some additions!

Thanks go to <a href="https://github.com/RoP09">RoP09</a>, <a href="https://github.com/tc-maxx">tc-maxx</a>, <a href="https://github.com/henfri">henfri</a>, <a href="https://github.com/MariusSchiffer">MariusSchiffer</a> and of course <a href="https://github.com/oyooyo">oyooyo</a> for their brillant work!


Took RoP09/tc-maxx last update that was posted here: https://www.mikrocontroller.net/topic/458856#6650683 and here https://github.com/tc-maxx/esp32-keyble

Fiddled around a bit to get it to run more stable.

Some changes/additions made:

- RSSI value for BLE connection
- battery state
- toggle function for lock
- MQTT endpoints for state, task and battery 
- no credentials in the sources: they go in `include/secrets.h`, which git ignores
- serial outputs in english
- changed partion table

## Development

Unit tests run on the host, without the board: `pio test -e native`. The
protocol code (`lib/eQ3`), the MQTT/WiFi/BLE flow (`lib/Bridge`) and the
message for Home Assistant (`lib/HomeAssistant`) are tested through their public
interfaces against fakes of the hardware in `test/support`, including a fake
Smart Lock that speaks the keyble protocol.

No local compiler is needed; the scripts run PlatformIO in Docker:

```powershell
scripts/test.ps1                  # native unit tests
scripts/test.ps1 run -e esp32dev  # firmware build
```

`scripts/test.sh` does the same from a POSIX shell. CI runs both on every pull
request. It also builds `esp32dev_syslog`, the firmware with a syslog server
set. That environment is only built, never flashed: its address is reserved for
documentation.

Both scripts ask git on your computer for the [firmware version](#firmware-version),
because in a git worktree the container cannot see the repository.

To check the lock connection on the bench without sending anything over MQTT,
open the serial monitor (115200 baud) and send `1`: the bridge runs a status
request exactly like MQTT command 1 and logs every step. Other commands are not
accepted over serial. The bridge reads the monitor only after it has joined WiFi
and connected to the broker.

### Log lines

Every bridge log line on the serial port has the form
`level=<level> area=<area> event=<event> <name>=<value> ...`. Boot output and
library diagnostics share the port in their own formats. An example line:

```
level=info area=Lock event=state_received state=locked code=3
```

- The levels are `error`, `warning`, `info`, `debug` and `trace`. The `info`
  lines and above show a whole status session. `trace` holds the raw lock
  messages.
- The areas are `Boot`, `WiFi`, `MQTT`, `BLE`, `Lock`, `Command` and `Log`.
- A value with spaces or special characters is quoted and escaped.
- `event=link_closed` is normal: the bridge closes the Bluetooth link itself
  after each session. `event=link_lost` is not: the link broke, or had to be
  given up because the lock did not respond as expected, for example
  `level=warning area=BLE event=link_lost reason=520 hci=0x08 cause="connection timeout"`.
- Before the bridge restarts itself it logs `event=restart reason=<reason>`,
  with the reason `wifi_join_failed`, `mqtt_connect_failed` or `ble_link_stuck`.

### Sending the log to a syslog server

The bridge can also send its log lines to a syslog server: over TCP, as RFC 5424
messages with octet counting, without TLS. Set the server in `include/secrets.h`
and build the firmware again. Every setting takes effect at build time.

| Setting | Default | Meaning |
|---|---|---|
| `SYSLOG_HOST` | not set | Host name or IPv4 address, for example `"syslog.example"` or `"192.0.2.1"`. Without it nothing is sent. |
| `SYSLOG_PORT` | `514` | TCP port of the receiver. |
| `SYSLOG_LEVEL` | `"info"` | The least severe level that is sent: `"error"`, `"warning"`, `"info"` or `"debug"`. |
| `SYSLOG_APP_NAME` | `"esp32-keyble"` | App name in the message header, at most 48 characters. |
| `SYSLOG_HOSTNAME` | `keyble-` and the last six digits of the MAC address | Device name in the message header, at most 255 characters. |

- App name and device name are visible ASCII without spaces. Anything else stops
  the build, as do an empty server name and an unknown level.
- `trace`, the raw lock messages, is available only over USB. A build with
  `SYSLOG_LEVEL "trace"` stops.
- The lines hold network names, the IP address and the lock state, and they are
  sent unencrypted.
- Set the server in one place. When a build flag sets `SYSLOG_HOST` too, the
  value in `secrets.h` wins.
- The receiver has to close the connection after it has read what the bridge
  sent. Only then does the bridge count the lines as delivered.

#### Times

The bridge has no clock, so the receiver stamps the lines when they arrive.
During a lock session WiFi is off, so the lines of a session arrive together
afterwards and have nearly the same time. `uptime`, the seconds since the bridge
started, shows the true spacing. A line from before a restart carries the
`uptime` of that earlier start. `seq`, the number of the line, is the order.

#### What the numbers say

- A gap in `seq` is a loss. `event=lines_dropped count=<n>` says how many lines
  are missing, and its own `seq` is the number of the last lost one. At level
  `error` only the gap shows.
- After a software restart, a crash or a watchdog reset the bridge first sends
  the lines it could not send before. `seq` goes on and `uptime` starts again.
  `event=started reset_reason=<reason>` is the border between the old and the
  new lines. It is a warning after a crash or a watchdog reset and an info line
  after a software restart, so at level `warning` it is missing after a software
  restart, and at level `error` always. `uptime` starting again shows the border
  then.
- The waiting lines are kept in RAM only. A power cut loses them, and `seq`
  starts again at 1. The same happens when the board is flashed over its USB
  serial adapter, when a new firmware has another buffer layout, and when the
  memory was damaged as a whole. If only some lines were damaged, they and the
  older ones are dropped and reported with `lines_dropped`.
- A line can arrive twice with the same `seq` and `uptime`, when the receiver did
  not confirm it the first time; one lost packet can be enough for that. After
  three tries without confirmation the lines count as dropped, although the
  receiver may have them. An attempt that a crash or a watchdog reset interrupts
  counts as one of the three.
- `event=delivery_failed` says that the server became unreachable, and
  `event=delivery_restored` that it is reachable again. Only these changes are
  logged, also when the bridge restarts in between: an outage that goes on is not
  reported again, except after a power-on. The bridge tries again after 5 seconds,
  then less often, about once a minute at the end.
- While the server does not answer, a command can take up to 2 seconds longer.

| `reason` of `delivery_failed` | Meaning |
|---|---|
| `lookup_failed` | The lookup gave no address: the name is unknown, no name server is set or answers, or the network stack was too busy to take it. |
| `lookup_timeout` | The name server did not answer within 5 seconds. |
| `connect_failed` | No TCP connection to the server and port. |
| `write_failed` | The connection broke before everything was sent. |
| `not_confirmed` | The lines were handed to the network stack, but the receiver did not close the connection properly in time, or closed it too early. The receiver or the network path can be the cause. |

#### Following a session in Loki

The lines of one session sort by `seq`. Put your own labels in front:

```logql
{<your labels>} | logfmt | area=~"Command|BLE|Lock"
{<your labels>} | logfmt | level=~"warning|error"
{<your labels>} | logfmt | event="lines_dropped"
```

#### Nothing arrives

First look at the log over USB.

- With `event=delivery_failed`, go by its reason.
- Without it, switch the power off and on first: after another restart the bridge
  does not repeat the failure of an outage that goes on. If it is still missing,
  check that the build has a `SYSLOG_HOST`. If it has one, the receiver took the
  bytes, which does not mean that it kept the lines. Check that it
  - allows the bridge as a sender,
  - expects plain TCP on that port, not UDP or TLS,
  - expects RFC 5424 with octet counting, not lines ended by a newline,
  - has no rate limit that silently drops the burst after a lock session.

## Setup

Every setting is compiled into the firmware, so build and upload it again after a change.

1. Get the lock's Bluetooth address, a user id and a user key, as [COLLECT_SECRETS.md](COLLECT_SECRETS.md) describes.
2. Copy `include/secrets.h.template` to `include/secrets.h`. Git ignores the new file.
3. Fill it in:

   | Setting | What goes in |
   |---|---|
   | `ssid`, `password` | Your WiFi network. |
   | `MqttServerName` | IPv4 address of the MQTT broker, written with commas: `MqttServerName(192, 0, 2, 10)`. A host name does not work. |
   | `MqttPort` | The broker's port for TLS, usually `8883`. |
   | `MqttUserName`, `MqttUserPass` | The bridge's user and password on the broker. |
   | `MqttTopic` | The first part of every topic of the bridge except the [Home Assistant](#home-assistant) discovery topic, without a slash at the end, for example `"keyble"`. It is also the MQTT client id, so two bridges on one broker need different ones. |
   | `KeyBleMac` | The lock's address in lower case with colons, like `"00:1a:22:aa:bb:cc"`. In upper case the bridge does not find the lock. |
   | `KeyBleUserKey` | The user key, 32 hex digits. |
   | `KeyBleUserId` | The user id, a number. |
   | `KeyBleKeyCode` | Can stay empty. Only the pair command reads it, and pairing is not implemented. |
   | `BlePowerValue` | Bluetooth transmit power. Can stay as it is. |

   The commented lines at the end are optional settings: [syslog](#sending-the-log-to-a-syslog-server), the [regular status check](#regular-status-check) and [Home Assistant](#home-assistant).

4. The bridge connects to the broker with TLS. For a broker without TLS, comment out `#define SECURE_MQTT_CON` in `src/main.cpp` and use the broker's plain port, usually `1883`.
5. Connect the board by USB, then build and upload with [PlatformIO](https://platformio.org/) installed on your computer. The Docker scripts under [Development](#development) build the firmware but cannot upload it.

   ```bash
   pio run -e esp32dev -t upload
   ```

6. Watch the log with `pio device monitor`. `event=joined` says that WiFi is up, `event=connected` that the broker took the bridge, and `event=result_published` that the first status request is done. Its `state` is `timeout` when the lock did not answer.

The bridge publishes the state at startup, after each command and after each [regular check or retry](#regular-status-check). All its topics start with the one in `MqttTopic`, except the [Home Assistant](#home-assistant) discovery topic.

Endpoints are:

- /availability online; the bridge is connected to the broker, offline; the connection broke
- /battery true for good, false for low
- /command 1 for status, 2 to unlock, 3 to lock, 4 to open and 5 to toggle)
- /lock_state for Home Assistant: locked, unlocked or open; locking, unlocking or opening while the bridge runs such a command; and unknown whenever there is no clear answer
- /rssi signalstrength
- /state as strings; locked, unlocked, open, moving, timeout
- /task working; if the lock has already received a command to be executed, waiting; ready to receive a command

The broker keeps the last value of `/availability`, `/state`, `/lock_state`, `/task`, `/battery` and `/rssi` (retained messages), so a client that subscribes later gets them at once. `/battery` comes only from a session in which the lock answered, and `/rssi` only from one in which the lock was heard.

A lock session takes the bridge off WiFi for a moment. `/availability` stays `online` meanwhile, and `/task` says `working`. This has two limits. The broker notices a dead connection only after about 20 seconds (1.5 times the keep-alive of 15 seconds). And a bridge that dies in the middle of a session, or cannot get back to WiFi or the broker after it, stays `online` until it is back. In that case `/task` stays `working`, because the result was never published.

Send commands without the retain flag. The bridge ignores a command that the broker kept and sends after a (re)connect, and clears it there. A command that moves the lock is also dropped when it has waited for more than 60 seconds, for example because the lock did not answer the command before it. Two toggles that wait together cancel each other out, and only the status is requested.

The /task endpoint is usefull, because the ESP toggles between WiFi and BLE connections. If the bridge is connected to WiFi and recieves a command via MQTT, it disables WiFi, connects to the lock via BLE, reconnects after the BLE task has finished and publishes the new state to the mqtt broker.

### Regular status check

The bridge asks the lock for its state by itself, so that a lock turned by hand is noticed. By default it does so 60 minutes after the last session of any kind. A check sends the lock a status request and moves nothing. It refreshes the state, the battery and the signal. It also runs without Home Assistant.

Set the interval in `include/secrets.h` and build the firmware again. It takes effect at build time, and any other value stops the build.

| Setting | Default | Meaning |
|---|---|---|
| `STATUS_CHECK_INTERVAL_MIN` | `60` | Minutes from the end of the last session to the next check: 5 to 10080 (one week). `0` switches every check and every retry off. |

After any session without a clear answer (locked, unlocked or open) the bridge asks for the state up to two more times: 5 minutes after the end of that session, and 5 minutes after the end of the first retry. Then the interval applies again. This follows a check, the request at boot, and also a command of yours that failed. **A retry only asks for the state. It never repeats the command that failed**, and a clear answer does not bring that command back. A clear answer ends the retries, and a new command takes their place.

**A command sent during a check or a retry is lost without a message**, because the bridge is off WiFi, as in every session. Measured sessions took 9 to 42 seconds; without an answer it is up to about 80 seconds, plus the time to reconnect. A command that arrives before WiFi goes off runs in place of the check or the retry. With `0` the bridge never contacts the lock by itself after the request at boot, also not after a failed command.

After the lock was turned by hand, the state can be out of date for up to one interval. How much battery of the lock the checks cost was not measured. The log says `event=status_check_due` when a check begins, and `event=status_retry_due` when a retry does.

### Home Assistant

After flashing, the lock appears in Home Assistant by itself, as one device. This needs Home Assistant 2024.11 or newer, with its MQTT integration on the same broker as the bridge. Before 2025.11, "Open", "Locking", "Unlocking" and "Opening" stay when no clear answer follows, until the next clear one; newer versions show "Unknown". While one of the three progress words stays, Home Assistant also greys out Open, and the Lock and Unlock buttons of its lock commands card. The button "Refresh status" still works and brings them back as soon as the lock answers.

If the broker has an access list, the bridge's user needs the right to write the discovery topic `homeassistant/device/keyble_<address>/config` (another prefix, if you set `HA_DISCOVERY_PREFIX`, replaces `homeassistant`), `<topic>/availability` and `<topic>/lock_state`. It also needs what the bridge needs without Home Assistant: to read and write `<topic>/command`, and to write `<topic>/state`, `<topic>/task`, `<topic>/battery` and `<topic>/rssi`. `<topic>` is `MqttTopic`, and `<address>` is the lock's Bluetooth address as 12 digits in lower case, without colons. A broker like Mosquitto drops what the user may not write without an error, and the bridge still logs it as published.

| Entity | Meaning |
|---|---|
| Lock | Lock, Unlock and Open, and the state of the lock. While a command runs, its progress, for example "Locking". The progress starts when the bridge turns to the lock, not when the button is pressed: a command that waits or is dropped shows none. |
| Battery | Good or low. |
| Bluetooth signal | How well the bridge hears the lock, in dBm. Diagnostic. |
| Busy | On while the bridge talks to the lock and cannot hear commands. Diagnostic. |
| Refresh status | A button that asks the lock for its state. It moves nothing. |

**Open unlatches the door.** Everybody who may use the lock in Home Assistant can lock, unlock and open it.

The device is "unavailable" only when the bridge is gone, not during a session. A bridge that dies in the middle of a session stays available, with "Busy" on, and the lock keeps showing the progress until the bridge is back.

#### Settings

Set them in `include/secrets.h` and build the firmware again. Every setting takes effect at build time.

| Setting | Default | Meaning |
|---|---|---|
| `HA_DISCOVERY` | `1` | `0` switches discovery off and removes the device. |
| `HA_DISCOVERY_PREFIX` | `"homeassistant"` | The discovery prefix, as set in Home Assistant. |
| `HA_DEVICE_NAME` | `"eQ-3 Smart Lock"` | Name of the device. |

Another name renames the device. Its identity comes from the lock's Bluetooth address, so it stays the same device with another name, topic or board. A value that cannot work stops the build, for example an empty name or a prefix with a slash at its end. Without a valid lock address no device appears, and the log says `event=discovery_skipped`.

#### Firmware version

The device shows the firmware version of the bridge, not of the lock. It comes from git at build time:

- A commit with a tag shows the tag.
- After later commits it shows the tag, the number of commits since then and `g` with the name of the commit, like `v1.0-3-g1a2b3c4`.
- Without any tag it is the name of the commit.

`-dirty` at the end means that files that git knows had changes that were not committed. A new file that was never added does not count, although it is compiled. After flashing, `git describe --tags --always --dirty` in the same unchanged checkout shows the same text.

The environment variable `FIRMWARE_VERSION` sets the version of a build instead. It works with the Docker scripts too. In a POSIX shell it holds for one command:

```bash
FIRMWARE_VERSION=1.2 pio run -e esp32dev
```

In PowerShell it stays set until you remove it:

```powershell
$env:FIRMWARE_VERSION = "1.2"
pio run -e esp32dev
Remove-Item Env:FIRMWARE_VERSION
```

Characters other than letters, digits, `.`, `_`, `+`, `-` and `/` become `_`. Without the variable and without git the version is `unknown`, and the build goes on. Everybody who may see the device in Home Assistant can read the version.

#### Automations

The entity IDs come from the name the device had when Home Assistant first saw it. A later change of `HA_DEVICE_NAME` leaves them as they are. With the default name, these two ask for the state every evening, and tell you when the bridge is gone or stays busy:

```yaml
automation:
  - alias: "Ask the lock for its state every evening"
    triggers:
      - trigger: time
        at: "22:00:00"
    actions:
      - action: button.press
        target:
          entity_id: button.eq_3_smart_lock_refresh_status
  - alias: "The lock's bridge needs a look"
    triggers:
      - trigger: state
        entity_id: lock.eq_3_smart_lock
        to: "unavailable"
        for: "00:05:00"
      - trigger: state
        entity_id: binary_sensor.eq_3_smart_lock_busy
        to: "on"
        for: "00:10:00"
    actions:
      - action: persistent_notification.create
        data:
          message: "The bridge of the lock is gone, or has been busy for too long."
```

#### Removing the device

Build with `HA_DISCOVERY 0` and flash. After a change of the prefix or of the lock address, or when the bridge is no longer used, the old message stays on the broker. Clear it there:

```bash
mosquitto_pub -h <broker> -r -n -t "homeassistant/device/keyble_<address>/config"
```

`<address>` is the lock's Bluetooth address: 12 digits in lower case, without colons. With another prefix, the topic starts with that one.

TODO
- register user feature
- error handling
- more endpoints like IP, uptime, etc.
- a command queue topic to get commands while the bridge was busy
- a nice 3D printed housing

Beside the ESP32 solutions, I have a modded verison of oyooyo's first implementaion running on a Pi Zero, with 5 locks permanently connected at the same time a (Batterys last around 2 month). The locks are managed with Node Red and integrated in a Loxone Smart Home with a Doorbird and an external RFID reader. If I have time I will upload this to github too.


Have fun!
