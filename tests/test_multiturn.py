"""Run the production encoder with synthetic SSI samples, without hardware."""
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
FIXTURE = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#define _2PI 6.2831853071795864769f
#define OUTPUT 1
#define HIGH 1
#define LOW 0
#define FSPI 0
#define MSBFIRST 0
#define SPI_MODE2 2
#include "zerohero_angle.h"
#include "position_limits.h"
#define PIN_ENC_A_CS 17
#define PIN_ENC_B_CS 38
static uint32_t now = 0;
uint32_t micros() { now += 1000; return now; }
void pinMode(uint8_t, int) {}
void digitalWrite(uint8_t, int) {}
struct SPISettings { SPISettings(int, int, int) {} };
struct SPIClass {
  uint32_t raw = 0; unsigned byte = 0;
  explicit SPIClass(int) {}
  void sample(float angle) { raw = uint32_t(angle / _2PI * 16384) << 1; }
  void beginTransaction(SPISettings) { byte = 0; }
  void endTransaction() {}
  uint16_t transfer16(uint16_t) { return uint16_t(raw); }
};
class Sensor {
public:
  float angle_prev = 0, min_elapsed_time = .0001f;
  uint32_t angle_prev_ts = 0;
  int32_t full_rotations = 0, vel_full_rotations = 0;
  virtual ~Sensor() {}
  virtual void init() { angle_prev = getSensorAngle(); }
  virtual float getSensorAngle() = 0;
  virtual void update() = 0;
  virtual float getMechanicalAngle() = 0;
  virtual float getAngle() = 0;
  virtual double getPreciseAngle() = 0;
  virtual float getVelocity() = 0;
  virtual int32_t getFullRotations() = 0;
};
'''
CHECKS = r'''
int main() {
  spiBus.raw = 0x8001;
  assert(sensorA.getSensorAngle() == 0); // Ignore the leading and trailing bits.
  spiBus.raw = 0xffff;
  assert(sensorA.getSensorAngle() < _2PI && sensorA.getSensorAngle() > 6.28f);
  spiBus.sample(6.20f); sensorA.init();
  spiBus.sample(.05f); sensorA.update();
  assert(sensorA.getFullRotations() == 1);
  assert(fabsf(sensorA.getAngle() - (_2PI + .05f)) < .001f);
  assert(sensorA.getVelocity() > 0 && sensorA.getVelocity() < 200);
  float before = sensorA.getAngle();
  sensorA.setCalibrationUnwrap(true); sensorA.setCalibrationUnwrap(false);
  assert(fabsf(sensorA.getAngle() - before) < .000001f);
  spiBus.sample(6.20f); sensorA.update();
  assert(sensorA.getFullRotations() == 0 && sensorA.getVelocity() < 0);
  spiBus.sample(4); sensorA.update();
  spiBus.sample(2); sensorA.update();
  spiBus.sample(.1f); sensorA.update();
  spiBus.sample(6.2f); sensorA.update();
  assert(sensorA.getFullRotations() == -1);
  assert(sensorA.getAngle() < 0 && sensorA.getMechanicalAngle() > 6);
  assert(fabs(sensorA.getPreciseAngle() - (-double(_2PI) + sensorA.getMechanicalAngle())) < 1e-10);
  spiBus.sample(3); sensorB.init();
  for (int turn = 0; turn < 3; ++turn) {
    spiBus.sample(5); sensorB.update();
    spiBus.sample(.1f); sensorB.update();
    spiBus.sample(3); sensorB.update();
  }
  assert(sensorB.getFullRotations() == 3);
  assert(fabsf(sensorB.getAngle() - (3 * _2PI + 3)) < .001f);
  float zero = sensorB.getAngle();
  assert(fabsf(sensorB.getAngle() - zero) < .00001f);
  assert(fabsf((zero - 2 * _2PI) - (zero - 2 * _2PI)) < .00001f);
  assert(fabsf(zerohero::nearestHome(.5f, 3 * _2PI + .3f) - .3f) < .0001f);
  assert(fabsf(zerohero::nearestHome(.5f, -3 * _2PI + .3f) - .3f) < .0001f);
}
'''

ZERO_FIXTURE = r'''
#include <map>
#include <string>
struct String : std::string {
  using std::string::string;
  String(const std::string& s) : std::string(s) {}
  String(float v, int) : std::string(std::to_string(v)) {}
};
struct Preferences {
  std::string selected;
  std::map<std::string, float> floats;
  std::map<std::string, uint8_t> bytes;
  void begin(const char* name, bool) { selected = name; }
  float getFloat(const char* k, float d) { return floats.count(k) ? floats[k] : d; }
  uint8_t getUChar(const char* k, uint8_t d) { return bytes.count(k) ? bytes[k] : d; }
  void putFloat(const char* k, float v) { floats[k] = v; }
  void putUChar(const char* k, uint8_t v) { bytes[k] = v; }
};
struct { template<class T> void print(T) {} template<class T> void println(T) {}
  void println(float, int) {} } Serial;
enum class Direction { UNKNOWN = 0, CW = 1, CCW = -1 };
struct BLDCMotor {
  MT6701SSI& sensor;
  Direction sensor_direction = Direction::CW;
  float sensor_offset = 0, target = 0;
  struct { void reset() {} } PID_angle, PID_velocity;
  explicit BLDCMotor(MT6701SSI& s) : sensor(s) {}
  float shaftAngle() { return int(sensor_direction) * sensor.getAngle() - sensor_offset; }
} motorA(sensorA), motorB(sensorB);
float targetPosA = 0, targetPosB = 0;
float bMinPos=-INFINITY, bMaxPos=INFINITY;
float aMinPos = -7.2f, aMaxPos = 4.3f;
#define B_MIN_POS (-INFINITY)
#define B_MAX_POS INFINITY
bool sleepA = true, sleepB = true;
void resetMitAxis(char) {}
void loadDamiaoConfig() {}
String setCurrentPositionAsZero(char axis, bool persist = true);
bool limitAUpper = false, limitALower = false, limitBUpper = false, limitBLower = false;
'''
ZERO_CHECKS = r'''
int main() {
  spiBus.sample(.4f); sensorA.init(); sensorB.init();
  zeroPrefs.floats["A_offset"] = 3 * _2PI + .3f;
  zeroPrefs.bytes["coord_mask"] = 3;
  loadZeroOffsetsFromFlash();
  assert(zeroPrefs.selected == "zh_ssi");
  // Status queries after failed initialization must not lock in a zero home,
  // even when the NVS coordinate-format mask has already been migrated.
  motorA.sensor_direction = Direction::UNKNOWN;
  assert(getRelativePosA() == 0 && !runtimeHomeAReady);
  spiBus.sample(2); sensorA.update();
  assert(getRelativePosA() == 0 && !runtimeHomeAReady);
  motorA.sensor_direction = Direction::CW;
  spiBus.sample(.4f); sensorA.update();
  assert(fabsf(getRelativePosA() - .1f) < .001f);
  assert(runtimeHomeAReady);
  for (int turn = 0; turn < 3; ++turn) {
    spiBus.sample(2); sensorA.update();
    spiBus.sample(4); sensorA.update();
    spiBus.sample(6); sensorA.update();
    spiBus.sample(.4f); sensorA.update();
  }
  assert(fabsf(getRelativePosA() - (3 * _2PI + .1f)) < .001f);
  setCurrentPositionAsZero('A');
  assert(fabsf(getRelativePosA()) < .001f);
  assert(homeAOffset >= 0 && homeAOffset < _2PI); // Persist phase, not startup turns.
  float stored = homeAOffset;
  aMinPos = -10; aMaxPos = 10;
  float absoluteTarget = getAbsoluteTargetA(targetPosA);
  assert(rebaseRuntimeTurn('A', 1).find("OK, REBASEA") == 0);
  assert(fabsf(getRelativePosA() - _2PI) < .001f);
  assert(fabsf(getAbsoluteTargetA(targetPosA) - absoluteTarget) < .001f);
  assert(homeAOffset == stored);
  assert(rebaseRuntimeTurn('A', -1).find("OK, REBASEA") == 0);
  sleepA = false;
  assert(rebaseRuntimeTurn('A', 1) == "ERR, REBASE_REQUIRES_SLEEP");
  assert(setAPositionLimits(-1, 1) == "ERR, ALIMIT_REQUIRES_FD");
  sleepA = true;
  assert(setAPositionLimits(1, -1).find("ERR, ALIMIT_RANGE") == 0);
  assert(setAPositionLimits(1, 2) == "ERR, ALIMIT_REQUIRES_SYMMETRIC_BOUNDS");
  assert(setAPositionLimits(-1, 1).find("OK, ALIMIT SET") == 0);
  assert(aMinPos == -1 && aMaxPos == 1);
  spiBus.sample(.2f); sensorA.update();
  assert(fabsf(getRelativePosA() + .2f) < .001f);
  assert(fabsf(getAbsoluteTargetA(2 * _2PI) - (runtimeHomeA + 2 * _2PI)) < .00001f);
  // Reboot loses turns but retains the zero's phase, not a stale 3-turn offset.
  sensorA.init(); loadZeroOffsetsFromFlash();
  assert(fabsf(getRelativePosA() + .2f) < .001f);
  motorB.sensor_direction = Direction::CCW;
  spiBus.sample(.4f);
  homeBOffset = .3f; zeroCoordMask = 1; runtimeHomeBReady = false;
  assert(fabsf(getRelativePosB() + .1f) < .001f); // Legacy raw-sensor zero migrates.
}
'''


class MultiturnTest(unittest.TestCase):
    def compile_run(self, extra, checks):
        globals_text = (ROOT / "Globals.h").read_text(encoding="utf-8")
        declaration = globals_text[globals_text.index("class MT6701SSI"):]
        declaration = declaration[:declaration.index("\n};") + 3]
        encoder = (ROOT / "Encoder.ino").read_text(encoding="utf-8").replace('#include "Globals.h"', '')
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory)
            (path / "test.cpp").write_text(FIXTURE + declaration + encoder + extra + checks, encoding="utf-8")
            result = subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                                     "-I", str(ROOT), str(path / "test.cpp"),
                                     "-o", str(path / "test.exe")], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([str(path / "test.exe")], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_actual_encoder_continuity(self):
        self.compile_run('', CHECKS)

    def test_actual_zero_and_boot_migration(self):
        zero = (ROOT / "Zero.ino").read_text(encoding="utf-8").replace('#include "Globals.h"', '')
        motor = (ROOT / "Motor.ino").read_text(encoding="utf-8")
        limit_end = motor.index('// Snapshot at the existing scan points:') if '// Snapshot at the existing scan points:' in motor else motor.index('void setupDriver(')
        limits = motor[motor.index('void applyPositionSoftLimit()'):limit_end]
        self.compile_run(ZERO_FIXTURE + zero + limits, ZERO_CHECKS)


if __name__ == "__main__":
    unittest.main()
