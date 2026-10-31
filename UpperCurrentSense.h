#pragma once

#include <SimpleFOC.h>
#include <math.h>

// Board-specific guard around the unchanged SimpleFOC ADC implementation.
// INA240A2 has a nominal mid-supply zero. A rail is never a valid zero.
class UpperCurrentSense : public InlineCurrentSense {
 public:
  UpperCurrentSense(float shunt, float gain, int u, int v, int sleepPin)
      : InlineCurrentSense(shunt, gain, u, v), sleepPin_(sleepPin) {}

  int init() override {
    fault_ = "NOT_INITIALIZED";
    initialized = false;
    // Do not learn PWM-induced current/saturation as the zero-current offset.
    digitalWrite(sleepPin_, LOW);
    delay(10);
    if (!InlineCurrentSense::init()) return 0;
    if ((_isset(pinA) && !validOffset(offset_ia)) ||
        (_isset(pinB) && !validOffset(offset_ib)) ||
        (_isset(pinC) && !validOffset(offset_ic))) {
      initialized = false;
      fault_ = "OFFSET_INVALID";
      return 0;
    }
    fault_ = nullptr;
    return 1;
  }

  PhaseCurrent_s getPhaseCurrents() override {
    if (!healthy()) return {0, 0, 0};
    PhaseCurrent_s phase = InlineCurrentSense::getPhaseCurrents();
    // Reconstruct the actual voltage from the same samples used by FOC,
    // including any phase/gain remapping performed by driverAlign().
    if (!validPhase(pinA, phase.a, offset_ia, gain_a) ||
        !validPhase(pinB, phase.b, offset_ib, gain_b) ||
        !validPhase(pinC, phase.c, offset_ic, gain_c)) {
      fault_ = "ADC_SATURATED";
      digitalWrite(sleepPin_, LOW); // Also stop open-loop alignment immediately.
      return {0, 0, 0};
    }
    return phase;
  }

  // Only call with all three bridge outputs commanded identically.
  bool checkZeroCurrent() {
    for (int i = 0; i < 8; ++i) {
      const PhaseCurrent_s phase = getPhaseCurrents();
      if (!healthy()) return false;
      if (fabsf(phase.a) > 0.10f || fabsf(phase.b) > 0.10f || fabsf(phase.c) > 0.10f) {
        fault_ = "ZERO_VECTOR_CURRENT";
        digitalWrite(sleepPin_, LOW);
        return false;
      }
      delay(1);
    }
    return true;
  }

  bool healthy() const { return initialized && fault_ == nullptr; }
  const char* faultText() const { return fault_ ? fault_ : "NONE"; }

 private:
  static bool validOffset(float v) { return isfinite(v) && v > 0.8f && v < 2.5f; }
  static bool validVoltage(float v) { return isfinite(v) && v > 0.025f && v < 3.275f; }
  static bool validPhase(int pin, float current, float offset, float gain) {
    if (!_isset(pin)) return true;
    return isfinite(gain) && fabsf(gain) > 1e-6f && validVoltage(current / gain + offset);
  }
  int sleepPin_;
  const char* fault_ = "NOT_INITIALIZED";
};
