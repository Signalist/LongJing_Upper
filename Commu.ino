#include "Globals.h"
#include "GatewayStreams.h"
#include <esp_random.h>
#include <lwip/sockets.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <esp_heap_caps.h>
#include <UpperIpcStack.h>

// ============================================================
// 通信对象和接收缓冲
// ============================================================

#if ENABLE_BLE
static QueueHandle_t bleCommands = nullptr;
BLEServer* bleServer = NULL;
BLECharacteristic* txCharacteristic = NULL;
BLECharacteristic* rxCharacteristic = NULL;
volatile bool bleDeviceConnected = false;
volatile uint32_t bleEpoch = 0;
struct BlePending {
  uint32_t epoch, received;
  char text[COMMAND_MAX_LENGTH + 1];
};
#endif

#if WIFI_MODE != WIFI_MODE_OFF
WiFiServer wifiServer(WIFI_TCP_PORT);
WiFiClient wifiClient;
static GatewayStream tcpInput;
static uint32_t tcpEpoch=0;
static bool tcpOnline=false;
#if WIFI_MODE == UPPER_WIFI_AP
static char apKey[17]={};
#endif
#endif

static GatewayStream usbInput;
static uint32_t usbEpoch=0;
static bool usbOnline=false;

// ============================================================
// BLE 函数
// ============================================================

#if ENABLE_BLE

void bleSendText(const String& msg) {
  // 直接发送，不查询 Notify 订阅状态
  if (txCharacteristic != NULL) {
    txCharacteristic->setValue(msg.c_str());
    txCharacteristic->notify();
  }
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server) {
    bleDeviceConnected = true;
  }

  void onDisconnect(BLEServer* server) {
    bleDeviceConnected = false;
    ++bleEpoch;
    server->getAdvertising()->start();
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) {
    String cmd = characteristic->getValue();
    if (cmd.length()!=strlen(cmd.c_str())) return;
    cmd.trim();

    if (cmd.length() == 0) {
      return;
    }

    if (cmd.length() > COMMAND_MAX_LENGTH || !bleCommands) {
      bleSendText("ERR, COMMAND_TOO_LONG_OR_UNAVAILABLE"); return;
    }
    BlePending pending = {bleEpoch, millis(), {}};
    cmd.toCharArray(pending.text, sizeof(pending.text));
    if (xQueueSend(bleCommands, &pending, 0) != pdTRUE) bleSendText("ERR, COMMAND_QUEUE_FULL");
  }
};

void setupBLE() {
  bleCommands = xQueueCreate(8, sizeof(BlePending));
  if (!bleCommands) { Serial.println("BLE queue allocation failed"); return; }
  // Startup-only diagnostics: distinguish prior heap damage from the SDK's
  // IPC stack exhaustion during Bluetooth interrupt allocation.
  TaskHandle_t ipc0 = xTaskGetHandle("ipc0");
  Serial.printf("BLE init: ipc0_stack=%u, heap_ok=%d, ipc0_stack_free=%u bytes\n",
                (unsigned)upperIpcStackBytes(0),
                heap_caps_check_integrity_all(true),
                ipc0 ? (unsigned)uxTaskGetStackHighWaterMark(ipc0) : 0U);
  BLEDevice::init(DEVICE_NAME);
  BLEDevice::setMTU(517);
  Serial.printf("BLE initialized: heap_ok=%d, ipc0_stack_free=%u bytes\n",
                heap_caps_check_integrity_all(true),
                ipc0 ? (unsigned)uxTaskGetStackHighWaterMark(ipc0) : 0U);

  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());

  BLEService* service = bleServer->createService(SERVICE_UUID);

  txCharacteristic = service->createCharacteristic(
    TX_CHAR_UUID,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  txCharacteristic->addDescriptor(new BLE2902());

  rxCharacteristic = service->createCharacteristic(
    RX_CHAR_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  rxCharacteristic->setCallbacks(new RxCallbacks());

  service->start();

  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->start();

  Serial.println("BLE started.");
}

#else

void setupBLE() {
  Serial.println("BLE disabled.");
}

#endif

// ============================================================
// WiFi 函数
// ============================================================

void setupWiFi() {
#if WIFI_MODE == UPPER_WIFI_AP
  // Do not activate a publicly known factory password. Local USB only.
  WiFi.mode(WIFI_AP);
  static const char alphabet[]="ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
  for(unsigned i=0;i<16;i++) apKey[i]=alphabet[esp_random()&31];
  if(!WiFi.softAP(WIFI_AP_SSID,apKey,1,0,1)) {
    apKey[0]=0;Serial.println("WiFi AP failed");return;
  }
  wifiServer.begin();
  Serial.print("WiFi AP started, IP=");Serial.println(WiFi.softAPIP());
#elif WIFI_MODE == WIFI_MODE_ROUTER || WIFI_MODE == WIFI_MODE_PHONE
  // Never hold up CAN or FOC waiting for a station association.
  WiFi.mode(WIFI_STA);
#if WIFI_MODE == WIFI_MODE_ROUTER
  WiFi.begin(WIFI_ROUTER_SSID,WIFI_ROUTER_PASS);
#else
  WiFi.begin(WIFI_PHONE_SSID,WIFI_PHONE_PASS);
#endif
#else
  Serial.println("WiFi disabled.");
#endif
}

#if ENABLE_CAN
uint32_t gatewayEpoch(uint8_t source) {
  switch(source) {
    case 0:return usbEpoch;
#if ENABLE_BLE
    case 1:return bleEpoch;
#endif
#if WIFI_MODE != WIFI_MODE_OFF
    case 2:return tcpEpoch;
#endif
    default:return 0;
  }
}
bool gatewayConnected(uint8_t source) {
  switch(source) {
    case 0:return usbOnline && bool(Serial);
#if ENABLE_BLE
    case 1:return bleDeviceConnected;
#endif
#if WIFI_MODE != WIFI_MODE_OFF
    case 2:return tcpOnline; // polled separately, without socket work in each FOC cycle
#endif
    case 3:return true;
    default:return false;
  }
}
bool gatewayWrite(uint8_t source,const char* msg) {
  if (!gatewayConnected(source)) return false;
  size_t n=strlen(msg);
  if(n>119) return false;
#if ENABLE_BLE
  if(source==1) {bleSendText(String(msg));return true;}
#endif
  if(source==3) return queueCanText(String(msg));
  char out[122]; memcpy(out,msg,n);out[n++]='\r';out[n++]='\n';
  if(source==0) {
    return Serial.availableForWrite()>=int(n) &&
           Serial.write(reinterpret_cast<const uint8_t*>(out),n)==n;
  }
#if WIFI_MODE != WIFI_MODE_OFF
  if(source==2) {
    // NetworkClient::write retries internally. Never let a slow peer
    // block the FOC loop or append a later reply to a partial write.
    if(::send(wifiClient.fd(),out,n,MSG_DONTWAIT)==int(n)) return true;
    wifiClient.stop();tcpOnline=false;tcpEpoch++;tcpInput.input.reset();
  }
#endif
  return false;
}
#endif

void handleWiFiCommand() {
#if WIFI_MODE != WIFI_MODE_OFF
  static uint32_t lastPoll=0;
  uint32_t now=millis();
  if(now==lastPoll) return;
  lastPoll=now;
#if WIFI_MODE != UPPER_WIFI_AP
  static bool listening=false;
  if(WiFi.status()!=WL_CONNECTED) {
    if(listening) {
      wifiClient.stop();wifiServer.end();listening=tcpOnline=false;
      ++tcpEpoch;tcpInput.input.reset();
    }
    return;
  }
  if(!listening) {wifiServer.begin();listening=true;}
#else
  if(!apKey[0]) return;
#endif
  uint8_t probe=0;
  if(tcpOnline && (!wifiClient.connected() ||
      (::recv(wifiClient.fd(),&probe,1,MSG_DONTWAIT|MSG_PEEK)==0 && !wifiClient.available()))) {
    wifiClient.stop();tcpOnline=false;++tcpEpoch;tcpInput.input.reset();
  }
  if(!tcpOnline) {
    WiFiClient client=wifiServer.accept();
    if(!client) return;
    wifiClient=client;wifiClient.setNoDelay(true);
    ++tcpEpoch;tcpOnline=true;tcpInput.input.reset();
    const char greeting[]="Connected to Upper3.0-FOC\r\n";
    if(::send(wifiClient.fd(),greeting,sizeof(greeting)-1,MSG_DONTWAIT)!=int(sizeof(greeting)-1)) {
      wifiClient.stop();tcpOnline=false;return;
    }
  }
  tcpInput.service(wifiClient,2);
#endif
}

void handleSerialCommand() {
  bool connected=bool(Serial);
  if(usbOnline!=connected) {
    usbOnline=connected;++usbEpoch;usbInput.input.reset();
#if WIFI_MODE == UPPER_WIFI_AP
    if(connected && apKey[0]) Serial.printf("WiFi AP %s TCP %u key %s\r\n",WIFI_AP_SSID,WIFI_TCP_PORT,apKey);
#endif
  }
  if(usbOnline) usbInput.service(Serial,0);
}

void handleBLECommand() {
#if ENABLE_BLE
  BlePending pending;
  if (!bleCommands || xQueueReceive(bleCommands, &pending, 0) != pdTRUE) return;
  if (!bleDeviceConnected || bleEpoch != pending.epoch || millis() - pending.received > 200) return;
#if ENABLE_CAN
  if (!strncmp(pending.text,"TX,",3)) {
    gatewayTx(1,pending.text,millis()-pending.received);
    return;
  }
#endif
  handleCommand(String(pending.text), 1);
#endif
}
