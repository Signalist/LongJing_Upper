#pragma once
#include <stdint.h>

// Actual successful IPC task allocation, zero if the linker wrapper was not used.
uint32_t upperIpcStackBytes(unsigned core);
