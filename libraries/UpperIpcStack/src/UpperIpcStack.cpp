#include "UpperIpcStack.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <string.h>

static uint32_t ipcStackBytes[2];

extern "C" BaseType_t __real_xTaskCreatePinnedToCore(
    TaskFunction_t code, const char* name, const uint32_t depth,
    void* arg, UBaseType_t priority, TaskHandle_t* handle, const BaseType_t core);

// Force a link error if a build forgets --wrap. A silently inactive workaround
// is worse than a build failure. Volatile keeps this reference in the image.
static decltype(&__real_xTaskCreatePinnedToCore) volatile realCreate =
    __real_xTaskCreatePinnedToCore;

uint32_t upperIpcStackBytes(unsigned core) {
  return realCreate && core < 2 ? ipcStackBytes[core] : 0;
}

// The SDK's IPC constructor runs before setup(). Changing sdkconfig macros in
// the sketch cannot resize its precompiled task. Wrap only this allocation,
// retaining the SDK's own IPC implementation and all other task parameters.
extern "C" BaseType_t __wrap_xTaskCreatePinnedToCore(
    TaskFunction_t code, const char* name, const uint32_t depth,
    void* arg, UBaseType_t priority, TaskHandle_t* handle, const BaseType_t core) {
  const bool ipc = name && core >= 0 && core < 2 &&
      priority == configMAX_PRIORITIES - 1 &&
      strcmp(name, core == 0 ? "ipc0" : "ipc1") == 0;
  const uint32_t bytes = ipc && depth < 2048 ? 2048 : depth;
  const BaseType_t result = __real_xTaskCreatePinnedToCore(
      code, name, bytes, arg, priority, handle, core);
  if (ipc && result == pdPASS) ipcStackBytes[core] = bytes;
  return result;
}
