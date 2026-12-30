#include "Globals.h"
#include <driver/gpio.h>
#include <esp_timer.h>

static bool led1State = false;
static uint32_t lastLed1ToggleMs = 0;
static esp_timer_handle_t communicationLedTimer = nullptr;
static bool led2Active = false;
static int64_t communicationLedDeadlineUs = 0;
static esp_timer_handle_t initLedTimer = nullptr;
static portMUX_TYPE initLedLock = portMUX_INITIALIZER_UNLOCKED;
static bool initLedActive = false;

static void toggleInitializationLed(void*) {
  portENTER_CRITICAL(&initLedLock);
  if (initLedActive) {
    led1State = !led1State;
    gpio_set_level(static_cast<gpio_num_t>(PIN_LED1), led1State);
    gpio_set_level(static_cast<gpio_num_t>(PIN_LED2), led1State);
  }
  portEXIT_CRITICAL(&initLedLock);
}

void startInitializationLed() {
  if (!initLedTimer) {
    esp_timer_create_args_t args = {};
    args.callback = toggleInitializationLed;
    args.name = "init-led";
    if (esp_timer_create(&args, &initLedTimer) != ESP_OK) return;
  }

  portENTER_CRITICAL(&initLedLock);
  initLedActive = true;
  led1State = true;
  gpio_set_level(static_cast<gpio_num_t>(PIN_LED1), 1);
  gpio_set_level(static_cast<gpio_num_t>(PIN_LED2), 1);
  portEXIT_CRITICAL(&initLedLock);
  if (esp_timer_start_periodic(initLedTimer, 50000) != ESP_OK) {
    stopInitializationLed();
  }
}

void stopInitializationLed() {
  if (initLedTimer) esp_timer_stop(initLedTimer);
  portENTER_CRITICAL(&initLedLock);
  initLedActive = false;
  led1State = true;
  gpio_set_level(static_cast<gpio_num_t>(PIN_LED1), 1);
  gpio_set_level(static_cast<gpio_num_t>(PIN_LED2), led2Active && communicationLedDeadlineUs > esp_timer_get_time());
  portEXIT_CRITICAL(&initLedLock);
  lastLed1ToggleMs = millis();
}

static void expireCommunicationLed(void*) {
  portENTER_CRITICAL(&initLedLock);
  const int64_t remainingUs = communicationLedDeadlineUs - esp_timer_get_time();
  if (remainingUs <= 0) {
    led2Active = false;
    if (!initLedActive) gpio_set_level(static_cast<gpio_num_t>(PIN_LED2), 0);
  }
  portEXIT_CRITICAL(&initLedLock);

  if (remainingUs > 0) esp_timer_start_once(communicationLedTimer, remainingUs);
}

void setupStatusLeds() {
  pinMode(PIN_LED1, OUTPUT);
  pinMode(PIN_LED2, OUTPUT);
  led1State = true;
  digitalWrite(PIN_LED1, HIGH);
  digitalWrite(PIN_LED2, LOW);
  esp_timer_create_args_t args = {};
  args.callback = expireCommunicationLed;
  args.name = "communication-led";
  if (esp_timer_create(&args, &communicationLedTimer) != ESP_OK) {
    communicationLedTimer = nullptr;
  }
  lastLed1ToggleMs = millis();
}

void markCommunicationActivity() {
  if (!communicationLedTimer) return;
  constexpr int64_t holdUs = LED2_HOLD_TIME_MS * 1000LL;
  portENTER_CRITICAL(&initLedLock);
  communicationLedDeadlineUs = esp_timer_get_time() + holdUs;
  const bool startTimer = !led2Active;
  led2Active = true;
  if (!initLedActive) gpio_set_level(static_cast<gpio_num_t>(PIN_LED2), 1);
  portEXIT_CRITICAL(&initLedLock);
  if (startTimer) esp_timer_start_once(communicationLedTimer, holdUs);
}

void updateStatusLeds() {
  uint32_t nowMs = millis();

  if (nowMs - lastLed1ToggleMs >= LED1_TOGGLE_INTERVAL_MS) {
    lastLed1ToggleMs = nowMs;
    led1State = !led1State;
    digitalWrite(PIN_LED1, led1State ? HIGH : LOW);
  }
}
