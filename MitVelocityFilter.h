#pragma once
#include <stdint.h>
#include <math.h>

// MIT derivative feedback must not inherit the ordinary velocity PID's 20 ms
// filter. Keep a short, independent filter and reset it across disable/wake.
class MitVelocityFilter {
 public:
  void reset() { initialized = false; value = 0; }
  float update(float raw, uint32_t now) {
    // Preserve invalidity so the MIT current calculation commands zero torque;
    // reporting a fabricated zero speed would leave the position term active.
    if (!isfinite(raw)) { reset(); return raw; }
    const uint32_t elapsed = now - previous;
    if (!initialized || elapsed > 100000U) {
      value = raw;
      initialized = true;
    } else if (elapsed != 0) {
      const float dt = elapsed * 1e-6f;
      value += (dt / (0.002f + dt)) * (raw - value);
    }
    previous = now;
    return value;
  }
 private:
  bool initialized = false;
  uint32_t previous = 0;
  float value = 0;
};
