#include <Arduino.h>
#include <esp_log.h>
#include <string>
#include "eQ3.h"
#include "WiFi.h"
#include "PubSubClient.h"
#include <esp_wifi.h>
#include <esp_bt.h>
#include <NimBLEDevice.h>
#include "secrets.h"
#include "HomeAssistant.h"
#include "HomeAssistantSettings.h"
#include "BridgeSettings.h"
#include <esp_task_wdt.h>
#include <esp_system.h>
#include "Bridge.h"
#include "Esp32BleTransport.h"
#include "Log.h"
#include "SyslogSettings.h"
#ifdef SYSLOG_HOST
#include <esp_attr.h>
#include "Esp32HostLookup.h"
#include "Esp32SyslogConnection.h"
#include "Mutex.h"
#include "Syslog.h"
#endif

#define SECURE_MQTT_CON // Comment this out to use the unsecure one
#ifdef SECURE_MQTT_CON
#include <WiFiClientSecure.h>
#else
#include <WiFiClient.h>
#endif

#define WDT_TIMEOUT 20 // WDT Timeout in seconds

const int GREEN_LED = 33;
const int RED_LED = 32;

// ---[Arduino adapters]--------------------------------------------------------
class ArduinoClock : public Clock
{
public:
  uint32_t millis() override { return ::millis(); }
  void delay(uint32_t ms) override { ::delay(ms); }
};

class ArduinoWifi : public WifiConnection
{
public:
  void begin() override { WiFi.begin(::ssid.c_str(), ::password.c_str()); }
  bool isConnected() override { return WiFi.status() == WL_CONNECTED; }
  void setEnabled(bool enabled) override { WiFi.mode(enabled ? WIFI_STA : WIFI_OFF); }
  int rssi() override { return WiFi.RSSI(); }
  std::string ssid() override { return WiFi.SSID().c_str(); }
  std::string localIp() override { return WiFi.localIP().toString().c_str(); }
};

void MqttCallback(char *topic, byte *payload, unsigned int length);

// How long the goodbye to the broker gets to leave the board before WiFi goes off.
const uint32_t MQTT_GOODBYE_MS = 200;

class ArduinoMqtt : public MqttConnection
{
public:
  explicit ArduinoMqtt(PubSubClient &client) : client(client) {}
  bool connect(const LastWill &will) override
  {
    client.setServer(MqttServerName, MqttPort);
    client.setCallback(&MqttCallback);
    makeRoomToConnect(will);
    return client.connect(MqttTopic.c_str(), MqttUserName.c_str(), MqttUserPass.c_str(),
                          will.topic.c_str(), MQTTQOS0, true, will.message.c_str());
  }
  void disconnect() override
  {
    if (!client.connected())
      return;
    client.disconnect();
    ::delay(MQTT_GOODBYE_MS);
  }
  bool connected() override { return client.connected(); }
  int state() override { return client.state(); }
  TlsError lastTlsError() override; // defined behind wifiClient
  bool subscribe(const std::string &topic) override { return client.subscribe(topic.c_str()); }
  bool publish(const std::string &topic, const std::string &message) override { return client.publish(topic.c_str(), message.c_str()); }
  bool publishRetained(const std::string &topic, const std::string &message) override
  {
    makeRoomFor(MQTT_MAX_HEADER_SIZE + 2 + topic.size() + message.size()); // the topic is behind its length
    return client.publish(topic.c_str(), message.c_str(), true);
  }
  bool clearRetained(const std::string &topic) override { return client.publish(topic.c_str(), "", true); }
  bool hasUnreadData() override; // defined behind wifiClient
  void loop() override { client.loop(); }

private:
  void makeRoomToConnect(const LastWill &will)
  {
    size_t size = MQTT_MAX_HEADER_SIZE + 10; // protocol name, version, flags, keep-alive
    const std::string *const texts[] = {&MqttTopic, &will.topic, &will.message, &MqttUserName, &MqttUserPass};
    for (const std::string *text : texts)
      size += 2 + text->size(); // each behind its length
    makeRoomFor(size);
  }

  // The client gives up on a packet that does not fit its buffer. The packets of publish(), subscribe() and
  // clearRetained() are smaller than the connect packet. Never call this in the message callback: the client
  // reads from the buffer there.
  void makeRoomFor(size_t packetSize)
  {
    if (packetSize > client.getBufferSize() && packetSize <= UINT16_MAX)
      client.setBufferSize(packetSize);
  }

  PubSubClient &client;
};

class Esp32BleRadio : public BleRadio
{
public:
  void powerOn() override
  {
    NimBLEDevice::init("");
    // Bluetooth - Set and output power parameter
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, BlePowerValue);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, BlePowerValue);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_SCAN, BlePowerValue);
    int pwrAdv = esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_ADV);
    int pwrScan = esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_SCAN);
    int pwrDef = esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_DEFAULT);
    // all should show index7, aka +9dbm
    Log::debug("BLE", "tx_power", {{"adv", pwrAdv}, {"scan", pwrScan}, {"default", pwrDef}});
  }
  void powerOff() override { NimBLEDevice::deinit(false); }
  bool linkIsUp() override
  {
    for (NimBLEClient *client : *NimBLEDevice::getClientList())
    {
      if (client->isConnected())
        return true;
    }
    return false;
  }
};

class Esp32Board : public Board
{
public:
  void setLeds(bool red, bool green) override
  {
    digitalWrite(RED_LED, red ? HIGH : LOW);
    digitalWrite(GREEN_LED, green ? HIGH : LOW);
  }
  void restart() override { ESP.restart(); }
  void feedWatchdog() override { esp_task_wdt_reset(); }
  void yield() override { ::yield(); }
  ResetReason resetReason() override
  {
    switch (esp_reset_reason())
    {
    case ESP_RST_POWERON:
      return {"power_on", false};
    case ESP_RST_EXT:
      return {"external_reset", false};
    case ESP_RST_SW:
      return {"software_restart", false};
    case ESP_RST_PANIC:
      return {"crash", true};
    case ESP_RST_INT_WDT:
      return {"interrupt_watchdog", true};
    case ESP_RST_TASK_WDT:
      return {"task_watchdog", true};
    case ESP_RST_WDT:
      return {"other_watchdog", true};
    case ESP_RST_DEEPSLEEP:
      return {"deep_sleep", false};
    case ESP_RST_BROWNOUT:
      return {"brownout", true};
    case ESP_RST_SDIO:
      return {"sdio_reset", false};
    default:
      return {"unknown", false};
    }
  }
};

// ---[Variables]---------------------------------------------------------------
#ifdef SECURE_MQTT_CON
WiFiClientSecure wifiClient;
#else
WiFiClient wifiClient;
#endif

PubSubClient mqttClient(wifiClient);

// What client.loop() itself asks before it reads.
bool ArduinoMqtt::hasUnreadData() { return wifiClient.available() > 0; }

TlsError ArduinoMqtt::lastTlsError()
{
#ifdef SECURE_MQTT_CON
  char text[128] = "";
  const int code = wifiClient.lastError(text, sizeof(text));
  return {code, text};
#else
  return {0, ""};
#endif
}

ArduinoClock arduinoClock;
ArduinoWifi arduinoWifi;
ArduinoMqtt arduinoMqtt(mqttClient);
Esp32BleRadio bleRadio;
Esp32Board board;

#ifdef SYSLOG_HOST
// Not cleared at startup, so that unsent lines survive a restart.
alignas(8) __NOINIT_ATTR uint8_t syslogMemory[SYSLOG_BUFFER_BYTES];
Esp32SyslogConnection syslogConnection;
Esp32HostLookup hostLookup;
Syslog *syslogClient;

class SyslogDelivery : public LogDelivery
{
public:
  void networkJoined() override { syslogClient->networkJoined(); }
  bool waitsForAddress() override { return syslogClient->waitsForAddress(); }
  void deliver() override { syslogClient->deliver(); }
};
SyslogDelivery logDelivery;

std::string syslogDeviceName()
{
#ifdef SYSLOG_HOSTNAME
  return SYSLOG_HOSTNAME;
#else
  uint8_t mac[6];
  esp_efuse_mac_get_default(mac);
  return defaultDeviceName(mac);
#endif
}

void sendLogToSyslog()
{
  // Only a power-on is known to lose the memory. After any other reset the buffer checks what it finds.
  const LogBuffer::OldLines oldLines = esp_reset_reason() == ESP_RST_POWERON ? LogBuffer::OldLines::Drop : LogBuffer::OldLines::Keep;
  syslogClient = new Syslog({SYSLOG_HOST, SYSLOG_PORT, SyslogSettings::level(SYSLOG_LEVEL), SYSLOG_APP_NAME, syslogDeviceName()},
                            syslogMemory, sizeof(syslogMemory), oldLines,
                            arduinoClock, syslogConnection, hostLookup);
  // Several tasks log. Under one lock the lines get their numbers in the order of the serial port. It
  // covers only these two local calls: neither logs, and the delivery runs outside of it.
  static Mutex sinkMutex;
  Log::setSink([](Log::Level level, const std::string &line) {
    MutexLock lock(sinkMutex, UINT32_MAX);
    Log::writeToConsole(level, line);
    syslogClient->append(level, line);
  });
}
#else
NoLogDelivery logDelivery;
#endif

Esp32BleTransport *bleTransport;
eQ3 *keyble;
Bridge *bridge;

void MqttCallback(char *topic, byte *payload, unsigned int length)
{
  bridge->onMqttMessage(std::string((char *)payload, length), mqttClient.retained());
}

// Runs the lock's connection state machine next to the Arduino loop.
void lockWorkerTask(void *params)
{
  auto *lock = (eQ3 *)params;
  while (lock->poll())
    yield();
}

// ---[Setup]-------------------------------------------------------------------
void setup()
{
#ifdef SECURE_MQTT_CON
  wifiClient.setInsecure();
#endif

  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  board.setLeds(true, false);
  delay(1000);
  Serial.begin(115200);
  Serial.setDebugOutput(true);
#ifdef SYSLOG_HOST
  sendLogToSyslog();
#endif

  bleTransport = new Esp32BleTransport();
  keyble = new eQ3(*bleTransport, arduinoClock, esp_random, KeyBleMac, KeyBleUserKey, KeyBleUserId);
  // pin to core 1 (where the Arduino main loop resides), priority 1
  xTaskCreatePinnedToCore(&lockWorkerTask, "worker", 10000, keyble, 1, nullptr, 1);

  bridge = new Bridge({MqttTopic, KeyBleKeyCode,
                       HomeAssistant::discoveryMessages(
                           {HA_DISCOVERY == 1, HA_DISCOVERY_PREFIX, HA_DEVICE_NAME, KeyBleMac, MqttTopic,
                            FIRMWARE_VERSION}),
                       STATUS_CHECK_INTERVAL_MIN},
                      arduinoWifi, arduinoMqtt, bleRadio, board, arduinoClock, *keyble, logDelivery);
  // Watch the boot too: the WiFi and MQTT waits in begin() feed the watchdog.
  esp_task_wdt_init(WDT_TIMEOUT, true); // Initialize ESP32 Task WDT
  esp_task_wdt_add(NULL);               // Subscribe to the Task WDT

  bridge->begin();
}

// ---[loop]--------------------------------------------------------------------
// Service console: "1" over USB serial requests the lock status, like MQTT command 1.
// Only the status request is accepted, so USB access cannot unlock or open the door.
void handleSerialConsole()
{
  while (Serial.available())
  {
    if (Serial.read() == '1')
      bridge->onMqttMessage("1");
  }
}

void loop()
{
  handleSerialConsole();
  bridge->loop();
}
