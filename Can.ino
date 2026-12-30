#include "Globals.h"
#include "CanTransport.h"

#if ENABLE_CAN
#include <driver/twai.h>

static bool canInstalled = false;
static bool queueCanText(const String& msg);
#include "GatewayPort.h"
static twai_message_t canBinaryQueue[16];
static uint8_t canBinaryHead = 0, canBinaryCount = 0;

static CanTextReceiver<COMMAND_MAX_LENGTH> canRx;
static String canTxQueue[8];
static uint8_t canTxHead = 0, canTxCount = 0, canTxMessage = 0, canTxSequence = 0;
static size_t canTxOffset = 0;
static uint32_t canTxStarted = 0;
static uint32_t canRxErrors = 0, canTxDrops = 0;

static void dropCanTx() {
  if (!canTxCount) return;
  canTxQueue[canTxHead] = "";
  canTxHead = (canTxHead + 1) % 8;
  --canTxCount;
  canTxOffset = 0;
  canTxSequence = 0;
  ++canTxMessage;
  canTxStarted = millis();
}

static bool queueCanText(const String& msg) {
  if (!canInstalled || !msg.length()) return false;
  if (canTxCount == 8 || msg.length() > 2048) { ++canTxDrops; return false; }
  if (!canTxCount) canTxStarted = millis();
  canTxQueue[(canTxHead + canTxCount) % 8] = msg;
  ++canTxCount;
  return true;
}
void canSendText(const String& msg) {queueCanText(msg);}

void canSendFrame(uint32_t id, const uint8_t* data, uint8_t dlc) {
  if (!canInstalled || id > 0x7ff || dlc > 8 || (dlc && !data)) return;
  if (gateway.local) {gateway.reply(id,data,dlc,true);return;}
  if (canBinaryCount == 16) { ++canTxDrops; return; }
  twai_message_t& frame = canBinaryQueue[(canBinaryHead + canBinaryCount) % 16];
  frame = {};
  frame.identifier = id;
  frame.data_length_code = dlc;
  memcpy(frame.data, data, dlc);
  ++canBinaryCount;
}

void setupCAN() {
#if UPPER4_ENABLE_PIN >= 0
  pinMode(UPPER4_ENABLE_PIN,INPUT_PULLUP);
#endif
  twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(
      gpio_num_t(PIN_CAN_TX), gpio_num_t(PIN_CAN_RX), TWAI_MODE_NORMAL);
  general.tx_queue_len = 8;
  general.rx_queue_len = 32;
  general.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED |
                          TWAI_ALERT_RX_QUEUE_FULL;
#if CAN_BITRATE == 1000000
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_1MBITS();
#elif CAN_BITRATE == 500000
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
#elif CAN_BITRATE == 250000
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_250KBITS();
#else
#error Unsupported CAN_BITRATE
#endif
  twai_filter_config_t filter = {};
  filter.acceptance_code = 0;
  filter.acceptance_mask = 0xffffffff; // Software routes 04/05/7ff and legacy text.
  filter.single_filter = true;
  esp_err_t err = twai_driver_install(&general, &timing, &filter);
  if (err == ESP_OK) {
    err = twai_start();
    if (err != ESP_OK) twai_driver_uninstall();
  }
  canInstalled = err == ESP_OK;
  Serial.printf("CAN init: %s, bitrate=%lu, RX=0x%03X, TX=0x%03X\n",
                esp_err_to_name(err), (unsigned long)CAN_BITRATE, CAN_COMMAND_ID, CAN_REPLY_ID);
}

String getCanInfo() {
  twai_status_info_t status = {};
  String result = "CAN=";
  if (!canInstalled || twai_get_status_info(&status) != ESP_OK) return result + "disabled_or_failed";
  const char* state = status.state == TWAI_STATE_RUNNING ? "running" :
                      status.state == TWAI_STATE_BUS_OFF ? "bus_off" :
                      status.state == TWAI_STATE_RECOVERING ? "recovering" : "stopped";
  result += state;
  result += ", CAN_BITRATE=" + String(CAN_BITRATE);
  result += ", CAN_RX_ID=" + String(CAN_COMMAND_ID, HEX);
  result += ", CAN_TX_ID=" + String(CAN_REPLY_ID, HEX);
  result += ", A_CAN=" + String(CAN_A_CONTROL_ID, HEX) + "/" + String(CAN_A_FEEDBACK_ID, HEX);
  result += ", B_CAN=" + String(CAN_B_CONTROL_ID, HEX) + "/" + String(CAN_B_FEEDBACK_ID, HEX);
  result += ", CAN_RX_ERRORS=" + String(canRxErrors);
  result += ", CAN_TX_DROPS=" + String(canTxDrops);
  result += ", CAN_TX_FAILED=" + String(status.tx_failed_count);
  return result;
}

static void pumpCanTx() {
  // Binary replies take priority over diagnostic text; submit at most one per cycle.
  if (canBinaryCount) {
    if (twai_transmit(&canBinaryQueue[canBinaryHead], 0) == ESP_OK) {
      canBinaryHead = (canBinaryHead + 1) % 16;
      --canBinaryCount;
    }
    return;
  }
  if (!canTxCount) return;
  if (uint32_t(millis() - canTxStarted) >= CAN_TX_TIMEOUT_MS) {
    ++canTxDrops;
    twai_clear_transmit_queue();
    dropCanTx();
    return;
  }
  const String& msg = canTxQueue[canTxHead];
  size_t remaining = msg.length() - canTxOffset;
  size_t count = remaining > 6 ? 6 : remaining;
  twai_message_t frame = {};
  frame.identifier = CAN_REPLY_ID;
  frame.data_length_code = count + 2;
  frame.data[0] = canTxSequence | (canTxOffset == 0 ? 0x80 : 0) | (count == remaining ? 0x40 : 0);
  frame.data[1] = canTxMessage;
  memcpy(frame.data + 2, msg.c_str() + canTxOffset, count);
  if (twai_transmit(&frame, 0) == ESP_OK) {
    canTxOffset += count;
    canTxSequence = (canTxSequence + 1) & 0x3f;
    if (canTxOffset == msg.length()) dropCanTx();
  }
}

void flushCanTx(uint32_t timeoutMs) {
  if (!canInstalled) return;
  const uint32_t started = millis();
  do {
    pumpCanTx();
    twai_status_info_t status = {};
    if (twai_get_status_info(&status) != ESP_OK || status.state != TWAI_STATE_RUNNING) return;
    if (!canBinaryCount && !canTxCount && !status.msgs_to_tx) return;
    delay(1);
  } while (uint32_t(millis() - started) < timeoutMs);
}

void handleCAN() {
  if (!canInstalled) return;
  if (gatewayPort.txFailed) {
    gatewayPort.txFailed=false;
    if (gateway.reserved()) gateway.cancel("OUTPUT");
  }
  gateway.tick(millis());
  serviceDamiaoPersistence();
  uint32_t alerts = 0;
  twai_read_alerts(&alerts, 0);
  if (alerts & TWAI_ALERT_RX_QUEUE_FULL) {
    if (gateway.reserved()) gateway.cancel("OVERFLOW");
    ++canRxErrors; canRx.reset(); twai_clear_receive_queue();
  }
  twai_status_info_t status = {};
  if (twai_get_status_info(&status) != ESP_OK) return;
  if (status.state == TWAI_STATE_BUS_OFF) {
    if (gateway.reserved()) gateway.cancel("BUS_OFF");
    stopCanMitAxes();
    canRx.reset();
    canTxDrops += canBinaryCount;
    canBinaryCount = 0;
    while (canTxCount) { ++canTxDrops; dropCanTx(); }
    twai_clear_receive_queue();
    twai_initiate_recovery();
    return;
  }
  if (status.state == TWAI_STATE_RECOVERING) return;
  if (status.state == TWAI_STATE_STOPPED) {
    twai_start();
    return;
  }
  if (canRx.expired(millis(), CAN_FRAGMENT_TIMEOUT_MS)) {
    ++canRxErrors; canRx.reset();
  }
  // Bound work per FOC iteration, including commands from a saturated bus.
  twai_message_t frame = {};
  for (uint8_t n = 0; n < 4 && twai_receive(&frame, 0) == ESP_OK; ++n) {
    if (frame.extd || frame.rtr) continue;
    if (gateway.consume(frame.identifier,frame.data,frame.data_length_code)) continue;
    if (handleMitFrame(frame.identifier, frame.data, frame.data_length_code)) continue;
    if (frame.identifier != CAN_COMMAND_ID) continue;
    static uint32_t messageStarted=0;
    if (frame.data_length_code && (frame.data[0]&0x80)) messageStarted=millis();
    int result = canRx.feed(frame.data, frame.data_length_code, millis());
    if (result < 0) ++canRxErrors;
    if (result > 0) {
      if (!strncmp(canRx.text,"TX,",3)) gatewayTx(3,canRx.text,millis()-messageStarted);
      else handleCommand(String(canRx.text), 3);
      canRx.reset();
      break;
    }
  }
  pumpCanTx();
}
#else
void canSendFrame(uint32_t, const uint8_t*, uint8_t) {}
void setupCAN() {}
void handleCAN() {}
void flushCanTx(uint32_t) {}
void canSendText(const String&) {}
String getCanInfo() { return "CAN=disabled"; }
#endif
