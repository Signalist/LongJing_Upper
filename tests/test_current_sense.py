"""Exercise the board's actual current-sense guard with deterministic ADC samples."""
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
STUB = r'''
#pragma once
#include <cmath>
#define LOW 0
#define _isset(pin) ((pin) != -12345)
static int sleepLevel = 1;
static float calibrationOffset = 1.58f;
static float sampleU = 0, sampleV = 0;
static bool initFails = false;
static int reads = 0;
inline void digitalWrite(int, int level) { sleepLevel = level; }
inline void delay(int) {}
struct PhaseCurrent_s { float a, b, c; };
class InlineCurrentSense {
public:
  InlineCurrentSense(float, float, int u, int v) : pinA(u), pinB(v) {}
  virtual int init() {
    if (sleepLevel != 0 || initFails) return 0;
    offset_ia = offset_ib = calibrationOffset;
    initialized = true;
    return 1;
  }
  virtual PhaseCurrent_s getPhaseCurrents() { ++reads; return {sampleU, sampleV, 0}; }
  bool initialized = false;
  float offset_ia = 0, offset_ib = 0, offset_ic = 0, gain_a = 1, gain_b = 1, gain_c = 1;
  int pinA, pinB, pinC = -12345;
};
'''
CHECKS = r'''
#include <cassert>
#include <cstring>
#include "UpperCurrentSense.h"
int main() {
  UpperCurrentSense sense(.02f, 50, 7, 8, 39);
  assert(sense.init() == 1 && sleepLevel == LOW && sense.healthy());
  assert(sense.checkZeroCurrent());
  sampleU = .05f; sampleV = -.04f;
  auto phase = sense.getPhaseCurrents();
  assert(phase.a == sampleU && phase.b == sampleV && sense.healthy());
  // Saturation must latch: a later zero sample cannot silently re-arm it.
  sampleU = 3.3f - sense.offset_ia;
  sleepLevel = 1;
  phase = sense.getPhaseCurrents();
  assert(!sense.healthy() && phase.a == 0 && phase.b == 0 && sleepLevel == LOW);
  assert(!strcmp(sense.faultText(), "ADC_SATURATED"));
  sampleU = sampleV = 0;
  int previousReads = reads;
  assert(!sense.checkZeroCurrent() && reads == previousReads);
  // A rail learned as a zero must fail initialization.
  calibrationOffset = 3.3f;
  assert(!sense.init() && !sense.initialized);
  assert(!strcmp(sense.faultText(), "OFFSET_INVALID"));
  calibrationOffset = 1.58f;
  assert(sense.init());
  sampleV = .2f;
  sleepLevel = 1;
  assert(!sense.checkZeroCurrent());
  assert(sleepLevel == LOW);
  assert(!strcmp(sense.faultText(), "ZERO_VECTOR_CURRENT"));
  sampleV = 0;
  assert(sense.init());
  sampleU = NAN;
  sense.getPhaseCurrents();
  assert(!sense.healthy());
  // Negative gain, as selected by current alignment, keeps the same rail test.
  sampleU = sampleV = 0;
  assert(sense.init());
  sense.gain_a = -1;
  sampleU = -(3.3f - sense.offset_ia);
  sense.getPhaseCurrents();
  assert(!sense.healthy());
  // Alignment may move the unmeasured phase into A. Do not test its zero as ADC.
  sampleU = sampleV = 0;
  assert(sense.init());
  sense.pinC = sense.pinA; sense.pinA = -12345;
  sense.offset_ic = sense.offset_ia;
  sense.offset_ia = 0;
  assert(sense.getPhaseCurrents().c == 0 && sense.healthy());
  initFails = true;
  assert(!sense.init() && !sense.healthy());
}
'''


class CurrentSenseTest(unittest.TestCase):
    def test_zero_calibration_and_runtime_faults(self):
        with tempfile.TemporaryDirectory() as folder:
            directory = pathlib.Path(folder)
            (directory / 'SimpleFOC.h').write_text(STUB)
            (directory / 'test.cpp').write_text(CHECKS)
            result = subprocess.run(
                ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                 '-I', str(directory), '-I', str(ROOT), str(directory / 'test.cpp'),
                 '-o', str(directory / 'test.exe')], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([str(directory / 'test.exe')], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_actual_wake_entry_points(self):
        motor = (ROOT / 'Motor.ino').read_text(encoding='utf8')
        wake = motor[motor.index('bool wakeAxis('):motor.index('String getAxisLimitText(')]
        fixture = r'''
#include <cassert>
#define HIGH 1
#define LOW 0
#define PIN_A_SLEEP 41
#define PIN_B_SLEEP 39
#define AXIS_MODE_MIT 3
#include "position_limits.h"
enum class Direction { UNKNOWN, CW };
float pa=0, pb=0, aMinPos=-7.2f, aMaxPos=7.2f, bMinPos=-INFINITY, bMaxPos=INFINITY;
float getRelativePosA() { return pa; }
float getRelativePosB() { return pb; }
struct { void print(char) {} void println(const char*) {} } Serial;
enum class FOCMotorStatus { motor_ready, failed };
struct BLDCMotor {
  FOCMotorStatus motor_status = FOCMotorStatus::motor_ready;
  Direction sensor_direction = Direction::CW;
  int enables = 0; bool enabled = false;
  void enable() { ++enables; enabled = true; }
} motorA, motorB;
struct BLDCDriver3PWM {
  float voltage_limit = 12;
  void setPwm(float a, float b, float c) { assert(a == b && b == c); }
} driverA, driverB;
struct UpperCurrentSense {
  bool good = true, zeroOk = true;
  bool healthy() { return good; }
  bool checkZeroCurrent() { return zeroOk; }
} currentSenseA, currentSenseB;
bool sleepA = true, sleepB = true;
int modeA = 1, modeB = 1;
BLDCMotor* getAxisMotor(char a) { return a == 'A' ? &motorA : a == 'B' ? &motorB : nullptr; }
bool canWakeNow() { return true; }
void digitalWrite(int, int) {}
void delay(int) {}
void applyVfoc() {}
void resetMitAxis(char) {}
void syncPositionTargetAfterWake(char) {}
void sleepAxis(char a) {
  (a == 'A' ? sleepA : sleepB) = true;
  (a == 'A' ? motorA : motorB).enabled = false;
}
void sleepAllAxis();
'''
        checks = r'''
int main() {
#if INIT_DIAGNOSTIC_ONLY
  assert(!wakeAxis('A') && sleepA && sleepB && !motorA.enabled);
  assert(!wakeAllAxis() && motorA.enables == 0 && motorB.enables == 0);
#else
  motorA.sensor_direction = Direction::UNKNOWN;
  assert(!wakeAxis('A') && motorA.enables == 0);
  motorA.sensor_direction = Direction::CW;
  pa = 8;
  assert(!wakeAxis('A') && motorA.enables == 0 && sleepA);
  pa = -8;
  assert(!wakeAxis('A') && motorA.enables == 0);
  pa = NAN;
  assert(!wakeAxis('A') && motorA.enables == 0);
  pa = 0;
  motorA.motor_status = FOCMotorStatus::failed;
  assert(!wakeAllAxis() && motorB.enables == 0);
  motorA.motor_status = FOCMotorStatus::motor_ready;
  currentSenseB.good = false;
  assert(!wakeAllAxis() && motorA.enables == 0);
  currentSenseB.good = true; currentSenseB.zeroOk = false;
  assert(!wakeAllAxis() && sleepA && sleepB && !motorA.enabled && !motorB.enabled);
  currentSenseB.zeroOk = true;
  assert(wakeAllAxis() && !sleepA && !sleepB && motorA.enabled && motorB.enabled);
  assert(!wakeAxis('X'));
#endif
}
'''
        with tempfile.TemporaryDirectory() as folder:
            directory = pathlib.Path(folder)
            for diagnostic in (0, 2):
                (directory / 'test.cpp').write_text(
                    '#define INIT_DIAGNOSTIC_ONLY ' + str(diagnostic) + '\n' + fixture + wake + checks)
                result = subprocess.run(
                    ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                     '-I', str(ROOT), str(directory / 'test.cpp'), '-o', str(directory / 'test.exe')],
                    capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                result = subprocess.run([str(directory / 'test.exe')], capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
    def test_dc_diagnostic_always_stops(self):
        source = (ROOT / 'Motor.ino').read_text(encoding='utf8')
        handler = source[source.index('void handleCurrentDiagnostics()'):source.index('float getMitRawVelocity(')]
        fixture = r'''
#include <cassert>
#include <cstdint>
#define LOW 0
#define PIN_B_FAULT 40
#define PIN_B_SLEEP 39
uint32_t currentVoltageTestUntil = 100, now = 99;
int faultLevel = 1, sleepLevel = 1, stops = 0;
struct { bool good = true; bool checkZeroCurrent() { return good; } } currentSenseB;
uint32_t millis() { return now; }
int digitalRead(int pin) { return pin == PIN_B_FAULT ? faultLevel : sleepLevel; }
void sleepAllAxis() { ++stops; sleepLevel = 0; }
void broadcastMsg(const char*) {}
'''
        checks = r'''
int main() {
  handleCurrentDiagnostics(); assert(stops == 0 && currentVoltageTestUntil == 100);
  now = 100; handleCurrentDiagnostics(); assert(stops == 1 && currentVoltageTestUntil == 0);
  currentVoltageTestUntil = 100; now = 10; sleepLevel = 1; currentSenseB.good = false;
  handleCurrentDiagnostics(); assert(stops == 2 && currentVoltageTestUntil == 0);
  currentVoltageTestUntil = 100; currentSenseB.good = true; sleepLevel = 1; faultLevel = 0;
  handleCurrentDiagnostics(); assert(stops == 3 && currentVoltageTestUntil == 0);
  currentVoltageTestUntil = 100; faultLevel = 1; sleepLevel = 0;
  handleCurrentDiagnostics(); assert(stops == 4 && currentVoltageTestUntil == 0);
  currentVoltageTestUntil = 100; now = UINT32_MAX - 100; sleepLevel = 1;
  handleCurrentDiagnostics(); assert(stops == 4 && currentVoltageTestUntil == 100);
}
'''
        with tempfile.TemporaryDirectory() as folder:
            directory = pathlib.Path(folder)
            (directory / 'test.cpp').write_text(fixture + handler + checks)
            result = subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                                     '-I', str(ROOT), str(directory / 'test.cpp'), '-o', str(directory / 'test.exe')],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([str(directory / 'test.exe')], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == '__main__':
    unittest.main()
