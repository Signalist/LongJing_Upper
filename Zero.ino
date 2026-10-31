#include "Globals.h"

// ============================================================
// Flash / NVS 对象和零位运行变量
// ============================================================

Preferences zeroPrefs;

// RAM only: calibration/startup turns and previous boots never select a home turn.
static float runtimeHomeA = 0.0f;
static float runtimeHomeB = 0.0f;
static bool runtimeHomeAReady = false;
static bool runtimeHomeBReady = false;

float homeAOffset = 0.0f;
float homeBOffset = 0.0f;

// Old data stored the raw sensor angle. Each bit records whether that axis has
// been converted to SimpleFOC shaft coordinates:
//   shaft_angle = sensor_direction * sensor_angle - sensor_offset
static const uint8_t ZERO_COORD_A = 0x01;
static const uint8_t ZERO_COORD_B = 0x02;
static const uint8_t ZERO_COORD_ALL =
    ZERO_COORD_A | ZERO_COORD_B;
static uint8_t zeroCoordMask = 0;

void loadZeroOffsetsFromFlash() {
  runtimeHomeAReady = runtimeHomeBReady = false;
  zeroPrefs.begin("zh_ssi", false);

  homeAOffset = zeroPrefs.getFloat("A_offset", 0.0f);
  homeBOffset = zeroPrefs.getFloat("B_offset", 0.0f);
  loadDamiaoConfig();
  uint8_t oldVersion = zeroPrefs.getUChar("coord_ver", 0);
  zeroCoordMask = zeroPrefs.getUChar(
      "coord_mask",
      oldVersion == 1 ? ZERO_COORD_ALL : 0);
}


void saveZeroOffsetsToFlash() {
  zeroPrefs.putFloat("A_offset", homeAOffset);
  zeroPrefs.putFloat("B_offset", homeBOffset);
  zeroPrefs.putUChar("coord_mask", zeroCoordMask);
  // Keep the old all-or-nothing key for compatibility with the first fix.
  zeroPrefs.putUChar(
      "coord_ver",
      zeroCoordMask == ZERO_COORD_ALL ? 1 : 0);
}


static bool ensureShaftCoordinateOffset(char axis) {
  uint8_t axisBit = 0;
  BLDCMotor* motor = nullptr;
  float* homeOffset = nullptr;

  if (axis == 'A') {
    axisBit = ZERO_COORD_A;
    motor = &motorA;
    homeOffset = &homeAOffset;
  } else if (axis == 'B') {
    axisBit = ZERO_COORD_B;
    motor = &motorB;
    homeOffset = &homeBOffset;

  } else {
    return false;
  }

  // A persisted coordinate format does not mean this boot has a valid
  // sensor direction. Never select a runtime home from UNKNOWN * angle.
  if (motor->sensor_direction == Direction::UNKNOWN) {
    return false;
  }
  if (zeroCoordMask & axisBit) {
    return true;
  }

  *homeOffset = zerohero::positive(
      (float)motor->sensor_direction * *homeOffset - motor->sensor_offset);
  zeroCoordMask |= axisBit;
  saveZeroOffsetsToFlash();

  Serial.print("Zero offset migrated to SimpleFOC shaft coordinates: ");
  Serial.println(axis);
  return true;
}


void printZeroOffsetsAtBoot() {
  Serial.println("Zero offsets loaded from Flash:");

  Serial.print("A_offset=");
  Serial.println(homeAOffset, 6);

  Serial.print("B_offset=");
  Serial.println(homeBOffset, 6);


}


float getRelativePosA() {
  if (!ensureShaftCoordinateOffset('A')) return 0.0f;
  sensorA.update();
  if (!runtimeHomeAReady) {
    runtimeHomeA = zerohero::nearestHome(motorA.shaftAngle(), homeAOffset);
    runtimeHomeAReady = true;
  }
  return motorA.shaftAngle() - runtimeHomeA;
}


float getRelativePosB() {
  if (!ensureShaftCoordinateOffset('B')) return 0.0f;
  sensorB.update();
  if (!runtimeHomeBReady) {
    runtimeHomeB = zerohero::nearestHome(motorB.shaftAngle(), homeBOffset);
    runtimeHomeBReady = true;
  }
  return motorB.shaftAngle() - runtimeHomeB;
}





float getAbsoluteTargetA(float relativeTarget) {
  if (!runtimeHomeAReady) getRelativePosA();
  return runtimeHomeA + relativeTarget;
}


float getAbsoluteTargetB(float relativeTarget) {
  if (!runtimeHomeBReady) getRelativePosB();
  return runtimeHomeB + relativeTarget;
}





String getCalibrationInfo() {
  String msg = "";

  msg += "A_offset=";
  msg += String(homeAOffset, 6);
  msg += ", B_offset=";
  msg += String(homeBOffset, 6);

  return msg;
}


String rebaseRuntimeTurn(char axis, int turns) {
  if (axis != 'A' && axis != 'B') return "ERR, UNKNOWN_AXIS";
  if (turns != 1 && turns != -1) return "ERR, REBASE_REQUIRES_PLUS_OR_MINUS_ONE";
  const bool isA = axis == 'A';
  if (!(isA ? sleepA : sleepB)) return "ERR, REBASE_REQUIRES_SLEEP";
  BLDCMotor& motor = isA ? motorA : motorB;
  if (motor.sensor_direction == Direction::UNKNOWN) return "ERR, ZERO_SENSOR_DIRECTION_UNKNOWN";
  const float position = isA ? getRelativePosA() : getRelativePosB();
  const float shifted = position + turns * _2PI;
  const float lower = isA ? aMinPos : bMinPos;
  const float upper = isA ? aMaxPos : bMaxPos;
  if (shifted < lower || shifted > upper) return "ERR, REBASE_POSITION_OUT_OF_RANGE";
  float& runtimeHome = isA ? runtimeHomeA : runtimeHomeB;
  float& target = isA ? targetPosA : targetPosB;
  runtimeHome -= turns * _2PI;
  target = zerohero::boundedPosition(target + turns * _2PI, lower, upper);
  motor.target = runtimeHome + target;
  motor.PID_angle.reset();
  motor.PID_velocity.reset();
  // No flash write or motor enable: only this boot's coordinate branch changes.
  return String("OK, REBASE") + axis + ", position=" + String(shifted, 6);
}

String setCurrentPositionAsZero(char axis, bool persist) {
  if (axis != 'A' && axis != 'B' && axis != 'X') return "ERR, UNKNOWN_AXIS";
  if ((axis != 'B' && motorA.sensor_direction == Direction::UNKNOWN) ||
      (axis != 'A' && motorB.sensor_direction == Direction::UNKNOWN))
    return "ERR, ZERO_SENSOR_DIRECTION_UNKNOWN";
  for (char a : {'A', 'B'}) {
    if (axis != 'X' && axis != a) continue;
    bool isA = a == 'A';
    BLDCMotor& motor = isA ? motorA : motorB;
    if (isA) sensorA.update(); else sensorB.update();
    float& runtimeHome = isA ? runtimeHomeA : runtimeHomeB;
    float& homeOffset = isA ? homeAOffset : homeBOffset;
    runtimeHome = motor.shaftAngle();
    homeOffset = zerohero::positive(runtimeHome);
    (isA ? runtimeHomeAReady : runtimeHomeBReady) = true;
    zeroCoordMask |= isA ? ZERO_COORD_A : ZERO_COORD_B;
    (isA ? targetPosA : targetPosB) = 0.0f;
    motor.target = runtimeHome;
    motor.PID_angle.reset();
    motor.PID_velocity.reset();
    // CAN targets belong to the old coordinate origin and must not resume.
    resetMitAxis(a);
  }
  if (persist) saveZeroOffsetsToFlash();
  return String("OK, ") + getCalibrationInfo();
}
