#include "Globals.h"
#include "DamiaoProtocol.h"
#include "driver/gpio.h"
#include "soc/gpio_reg.h"

// ============================================================
// 电机对象定义
// ============================================================

// Keep nSLEEP under explicit application control. This matches the proven
// Upper2.0 path and isolates bridge wake-up from SimpleFOC driver state.
BLDCDriver3PWM driverA(PIN_A_U, PIN_A_V, PIN_A_W);
BLDCDriver3PWM driverB(PIN_B_U, PIN_B_V, PIN_B_W);

BLDCMotor motorA(MOTOR_A_POLE_PAIRS, MOTOR_A_PHASE_RESISTANCE, MOTOR_A_KV_RATING, MOTOR_A_LQ, MOTOR_A_LD);
BLDCMotor motorB(MOTOR_B_POLE_PAIRS, MOTOR_B_PHASE_RESISTANCE, MOTOR_B_KV_RATING, MOTOR_B_LQ, MOTOR_B_LD);

UpperCurrentSense currentSenseA(CURRENT_SHUNT_RESISTANCE, CURRENT_SENSE_GAIN,
                                PIN_A_CURRENT_U, PIN_A_CURRENT_V, PIN_A_SLEEP);
UpperCurrentSense currentSenseB(CURRENT_SHUNT_RESISTANCE, CURRENT_SENSE_GAIN,
                                PIN_B_CURRENT_U, PIN_B_CURRENT_V, PIN_B_SLEEP);

// 当前 FOC 最大输出电压，运行时可由 VF 指令修改，断电后恢复默认值
float Vfoc = FOC_VOLTAGE_LIMIT_DEFAULT;
float Ifoc = FOC_CURRENT_LIMIT_DEFAULT; // Legacy simultaneous IF setting.
float IfocA = FOC_CURRENT_LIMIT_DEFAULT, IfocB = FOC_CURRENT_LIMIT_DEFAULT;
float aMaxVel = A_MAX_VEL;
float bMaxVel = B_MAX_VEL;
float bMinPos = B_MIN_POS;
float bMaxPos = B_MAX_POS;
float aMinPos = A_MIN_POS;
float aMaxPos = A_MAX_POS;

// PID gains are persisted in ESP32 NVS. The values in setupMotor() are used
// only when no saved value exists yet.
Preferences pidPrefs;
static bool pidPrefsReady = false;

// ============================================================
// 电机目标和模式变量
// ============================================================

uint8_t modeA = AXIS_MODE_VELOCITY;
uint8_t modeB = AXIS_MODE_VELOCITY;

float targetVelA = 0.0f;
float targetVelB = 0.0f;

float targetPosA = 0.0f;
float targetPosB = 0.0f;

// FOC current torque mode q-axis current commands, unit: A
float targetIqA = 0.0f;
float targetIqB = 0.0f;

// ============================================================
// sleep 状态
// ============================================================

bool sleepA = true;
bool sleepB = true;
static uint32_t currentVoltageTestUntil = 0;

// ============================================================
// 软限位状态
// ============================================================

bool limitAUpper = false;
bool limitALower = false;
bool limitBUpper = false;
bool limitBLower = false;

String axisModeToString(uint8_t mode) {
  if (mode == AXIS_MODE_MIT) return "MIT";
  if (mode == AXIS_MODE_VELOCITY) {
    return "VEL";
  }
  if (mode == AXIS_MODE_TORQUE) {
    return "TORQUE";
  }
  return "POS";
}


void applyVfoc() {
  driverA.voltage_limit = Vfoc;
  driverB.voltage_limit = Vfoc;

  motorA.updateVoltageLimit(Vfoc);
  motorB.updateVoltageLimit(Vfoc);
}


void setVfoc(float value, uint8_t source) {
  Vfoc = constrain(value, 0.2f, FOC_VOLTAGE_LIMIT_MAX);
  applyVfoc();

  String msg = "";
  msg += "OK, VF=";
  msg += String(Vfoc, 4);

  sendReply(source, msg);
}


String getVfocInfo() {
  String msg = "";
  msg += "Vfoc=";
  msg += String(Vfoc, 4);
  return msg;
}


void applyIfoc() {
  targetIqA = constrain(targetIqA, -IfocA, IfocA);
  targetIqB = constrain(targetIqB, -IfocB, IfocB);

  if (modeA == AXIS_MODE_TORQUE) motorA.target = targetIqA;
  if (modeB == AXIS_MODE_TORQUE) motorB.target = targetIqB;

  motorA.updateCurrentLimit(IfocA);
  motorB.updateCurrentLimit(IfocB);
}


void setIfoc(float value, uint8_t source) {
  Ifoc = constrain(value, 0.0f, FOC_CURRENT_LIMIT_MAX);
  IfocA = IfocB = Ifoc;
  applyIfoc();
  sendReply(source, "OK, IF=" + String(Ifoc, 4));
}


String getIfocInfo() {
  String msg = "IfocA=" + String(IfocA, 4) + ", IfocB=" + String(IfocB, 4);
  return msg;
}


static BLDCMotor* getAxisMotor(char axis) {
  if (axis == 'A') return &motorA;
  if (axis == 'B') return &motorB;
  return nullptr;
}


static PIDController* getAxisPid(BLDCMotor& motor, char loopType) {
  if (loopType == 'V') return &motor.PID_velocity;
  if (loopType == 'P') return &motor.PID_angle;
  return nullptr;
}


static void makePidKey(char* key, char loopType, char axis, char gainType) {
  key[0] = loopType;
  key[1] = axis;
  key[2] = gainType;
  key[3] = '\0';
}


static bool ensurePidPrefsReady() {
  if (pidPrefsReady) return true;
  pidPrefsReady = pidPrefs.begin("zh_pid_ssi", false);
  return pidPrefsReady;
}


static void loadPidValuesForAxis(char loopType, char axis) {
  BLDCMotor* motor = getAxisMotor(axis);
  if (motor == nullptr) return;

  PIDController* pid = getAxisPid(*motor, loopType);
  if (pid == nullptr) return;

  char key[4];
  makePidKey(key, loopType, axis, 'P');
  pid->P = pidPrefs.getFloat(key, pid->P);
  makePidKey(key, loopType, axis, 'I');
  pid->I = pidPrefs.getFloat(key, pid->I);
  makePidKey(key, loopType, axis, 'D');
  pid->D = pidPrefs.getFloat(key, pid->D);
  pid->reset();
}


void loadPidValuesFromFlash() {
  if (!ensurePidPrefsReady()) {
    Serial.println("PID NVS open failed, using compiled defaults.");
    return;
  }

  loadPidValuesForAxis('V', 'A');
  loadPidValuesForAxis('V', 'B');
  loadPidValuesForAxis('P', 'A');
  loadPidValuesForAxis('P', 'B');
  Serial.println("PID values loaded from NVS.");
}


static bool savePidValuesForAxis(char loopType, char axis) {
  BLDCMotor* motor = getAxisMotor(axis);
  if (motor == nullptr) return false;

  PIDController* pid = getAxisPid(*motor, loopType);
  if (pid == nullptr) return false;

  char key[4];
  makePidKey(key, loopType, axis, 'P');
  bool savedP = pidPrefs.putFloat(key, pid->P) == sizeof(float);
  makePidKey(key, loopType, axis, 'I');
  bool savedI = pidPrefs.putFloat(key, pid->I) == sizeof(float);
  makePidKey(key, loopType, axis, 'D');
  bool savedD = pidPrefs.putFloat(key, pid->D) == sizeof(float);
  return savedP && savedI && savedD;
}


// Upper-only RID70..75: position P/I/D, then velocity P/I/D.
float getAxisPidGain(char axis, uint8_t rid) {
  BLDCMotor* motor = getAxisMotor(axis);
  if (!motor || rid < 0x70 || rid > 0x75) return NAN;
  PIDController* pid = getAxisPid(*motor, rid < 0x73 ? 'P' : 'V');
  const uint8_t gain = (rid - 0x70) % 3;
  return gain == 0 ? pid->P : gain == 1 ? pid->I : pid->D;
}
bool setAxisPidGain(char axis, uint8_t rid, float value) {
  BLDCMotor* motor = getAxisMotor(axis);
  if (!motor || rid < 0x70 || rid > 0x75 || !isfinite(value) || value < 0) return false;
  PIDController* pid = getAxisPid(*motor, rid < 0x73 ? 'P' : 'V');
  const uint8_t gain = (rid - 0x70) % 3;
  if (getAxisPidGain(axis, rid) != value) {
    sleepAxis(axis);
    (gain == 0 ? pid->P : gain == 1 ? pid->I : pid->D) = value;
    pid->reset();
  }
  return true;
}
bool saveCanPidValues() {
  if (!ensurePidPrefsReady()) return false;
  bool ok = true;
  for (char axis : {'A', 'B'}) for (char loop : {'P', 'V'})
    ok = savePidValuesForAxis(loop, axis) && ok;
  return ok;
}

static String getSinglePidInfo(char loopType, char axis) {
  BLDCMotor* motor = getAxisMotor(axis);
  if (motor == nullptr) return "ERR, UNKNOWN_AXIS";

  PIDController* pid = getAxisPid(*motor, loopType);
  if (pid == nullptr) return "ERR, UNKNOWN_PID_LOOP";

  String msg = "";
  msg += loopType;
  msg += axis;
  msg += "_PID=";
  msg += String(pid->P, 4);
  msg += ",";
  msg += String(pid->I, 4);
  msg += ",";
  msg += String(pid->D, 4);
  return msg;
}


String getPidInfo(char loopType, char axis) {
  if (loopType != 'V' && loopType != 'P') {
    return "ERR, UNKNOWN_PID_LOOP";
  }

  if (axis == '\0') {
    String msg = getSinglePidInfo(loopType, 'A');
    msg += "\n";
    msg += getSinglePidInfo(loopType, 'B');
    msg += "\n";
    return msg;
  }

  return getSinglePidInfo(loopType, axis);
}


static bool applyPidValuesToAxis(char loopType, char axis, float p, float i, float d) {
  BLDCMotor* motor = getAxisMotor(axis);
  if (motor == nullptr) return false;

  PIDController* pid = getAxisPid(*motor, loopType);
  if (pid == nullptr) return false;

  pid->P = p;
  pid->I = i;
  pid->D = d;

  // Clear the old integral/derivative history so the new gain starts cleanly.
  pid->reset();
  return true;
}


bool setPidValues(char loopType, char axis, float p, float i, float d, uint8_t source) {
  if ((loopType != 'V' && loopType != 'P') ||
      (axis != '\0' && axis != 'A' && axis != 'B')) {
    sendReply(source, "ERR, PID_FORMAT, USE_VPID<P,I,D>_OR_VAPID<P,I,D>");
    return false;
  }

  bool ok = true;
  if (axis == '\0') {
    ok = applyPidValuesToAxis(loopType, 'A', p, i, d) &&
         applyPidValuesToAxis(loopType, 'B', p, i, d);
  } else {
    ok = applyPidValuesToAxis(loopType, axis, p, i, d);
  }

  if (!ok) {
    sendReply(source, "ERR, PID_SET_FAILED");
    return false;
  }

  if (!ensurePidPrefsReady()) {
    sendReply(source, "ERR, PID_NVS_OPEN_FAILED, RAM_UPDATED_NOT_SAVED");
    return false;
  }

  bool saved = true;
  if (axis == '\0') {
    bool savedA = savePidValuesForAxis(loopType, 'A');
    bool savedB = savePidValuesForAxis(loopType, 'B');
    saved = savedA && savedB;
  } else {
    saved = savePidValuesForAxis(loopType, axis);
  }

  if (!saved) {
    sendReply(source, "ERR, PID_NVS_WRITE_FAILED, RAM_UPDATED_NOT_FULLY_SAVED");
    return false;
  }

  String msg = "OK, ";
  msg += loopType;
  if (axis != '\0') {
    msg += axis;
  }
  msg += "_PID=";
  msg += String(p, 4);
  msg += ",";
  msg += String(i, 4);
  msg += ",";
  msg += String(d, 4);
  sendReply(source, msg);
  return true;
}


void sleepAxis(char axis) {
  resetMitAxis(axis);
  if (axis == 'A') {
    targetVelA = 0.0f;
    targetIqA = 0.0f;
    if (driverA.initialized) motorA.disable();
    digitalWrite(PIN_A_SLEEP, LOW);
    sleepA = true;
  } else if (axis == 'B') {
    targetVelB = 0.0f;
    targetIqB = 0.0f;
    if (driverB.initialized) motorB.disable();
    digitalWrite(PIN_B_SLEEP, LOW);
    sleepB = true;
  }
}


static void syncPositionTargetAfterWake(char axis) {
  if (axis == 'A' && modeA == AXIS_MODE_POSITION) {
    motorA.updateTorqueControlType(TorqueControlType::foc_current);
    motorA.updateMotionControlType(MotionControlType::angle);
    targetPosA = getRelativePosA();
    motorA.target = getAbsoluteTargetA(targetPosA);
    motorA.PID_angle.reset();
    motorA.PID_velocity.reset();
  } else if (axis == 'B' && modeB == AXIS_MODE_POSITION) {
    motorB.updateTorqueControlType(TorqueControlType::foc_current);
    motorB.updateMotionControlType(MotionControlType::angle);
    targetPosB = getRelativePosB();
    motorB.target = getAbsoluteTargetB(targetPosB);
    motorB.PID_angle.reset();
    motorB.PID_velocity.reset();
  }
}


bool wakeAxis(char axis) {
#if INIT_DIAGNOSTIC_ONLY
  // Calibration diagnostics must never be armed by serial or CAN commands.
  sleepAllAxis();
  return false;
#endif
  BLDCMotor* motor = getAxisMotor(axis);
  if (!motor || motor->motor_status != FOCMotorStatus::motor_ready || !canWakeNow()) return false;
  if (motor->sensor_direction == Direction::UNKNOWN) return false;
  // Enabling must not launch an unsolicited boundary recovery move.
  const float position = axis == 'A' ? getRelativePosA() : getRelativePosB();
  if (!position_limits::contains(position, axis == 'A' ? aMinPos : bMinPos,
                                 axis == 'A' ? aMaxPos : bMaxPos)) {
    sleepAxis(axis);
    Serial.print(axis); Serial.println(" ERR, WAKE_POSITION_OUTSIDE_LIMIT");
    return false;
  }
  UpperCurrentSense& sense = axis == 'A' ? currentSenseA : currentSenseB;
  if (!sense.healthy()) return false;
  if (axis == 'A') digitalWrite(PIN_A_SLEEP, HIGH);
  else digitalWrite(PIN_B_SLEEP, HIGH);
  delay(10); // MS8313 wake settling before FOC resumes.
  applyVfoc();
  motor->enable();
  BLDCDriver3PWM& driver = axis == 'A' ? driverA : driverB;
  driver.setPwm(driver.voltage_limit / 2, driver.voltage_limit / 2, driver.voltage_limit / 2);
  delay(2);
  const bool zeroOk = sense.checkZeroCurrent();
  driver.setPwm(0, 0, 0);
  if (!zeroOk) { sleepAllAxis(); return false; }
  if ((axis == 'A' ? modeA : modeB) == AXIS_MODE_MIT) resetMitAxis(axis);
  syncPositionTargetAfterWake(axis);
  if (axis == 'A') sleepA = false;
  else sleepB = false;
  return true;
}


void sleepAllAxis() {
  sleepAxis('A');
  sleepAxis('B');
}


bool wakeAllAxis() {
  // An all-axis request must not energize B when A failed initialization.
  if (motorA.motor_status != FOCMotorStatus::motor_ready ||
      motorB.motor_status != FOCMotorStatus::motor_ready ||
      !currentSenseA.healthy() || !currentSenseB.healthy() || !canWakeNow()) {
    sleepAllAxis();
    return false;
  }
  bool okA = wakeAxis('A');
  bool okB = wakeAxis('B');
  if (!okA || !okB) sleepAllAxis();
  return okA && okB;
}


String getAxisLimitText(bool upper, bool lower) {
  if (upper && lower) {
    return "BOTH";
  }

  if (upper) {
    return "UPPER";
  }

  if (lower) {
    return "LOWER";
  }

  return "NONE";
}


void applyPositionSoftLimit() {
  const float positionA = getRelativePosA();
  const float positionB = getRelativePosB();
  limitAUpper = positionA >= aMaxPos;
  limitALower = positionA <= aMinPos;
  limitBUpper = positionB >= bMaxPos;
  limitBLower = positionB <= bMinPos;
  return;
}


String setAPositionLimits(float lower, float upper) {
  if (!position_limits::valid(lower, upper)) return "ERR, ALIMIT_RANGE, REQUIRE_LOWER_LT_UPPER";
  if (lower != -upper) return "ERR, ALIMIT_REQUIRES_SYMMETRIC_BOUNDS";
  if (!sleepA) return "ERR, ALIMIT_REQUIRES_FD";
  if (motorA.sensor_direction == Direction::UNKNOWN) return "ERR, ALIMIT_SENSOR_DIRECTION_UNKNOWN";
  const float position = getRelativePosA();
  // Reject shrinking past the actual position; do not arm a boundary recovery move.
  if (!position_limits::contains(position, lower, upper)) return "ERR, ALIMIT_CURRENT_POSITION_OUTSIDE";
  aMinPos = lower;
  aMaxPos = upper;
  targetPosA = zerohero::boundedPosition(targetPosA, aMinPos, aMaxPos);
  motorA.target = getAbsoluteTargetA(targetPosA);
  motorA.PID_angle.reset();
  motorA.PID_velocity.reset();
  limitAUpper = position >= aMaxPos;
  limitALower = position <= aMinPos;
  return String("OK, ALIMIT SET, lower=") + String(aMinPos, 6) +
         ", upper=" + String(aMaxPos, 6);
}

// Snapshot at the existing scan points: no added voltage or extra movement.
// Slower B alignment scan for tracking diagnosis; ordinary FOC timing is unchanged.
unsigned focAlignmentStepDelayMs(FOCMotor* motor) { return motor == &motorB ? 4 : 2; }

void focAlignmentDiagnostic(FOCMotor* motor, const char* stage) {
#if 1 // Alignment trace; runs only during calibration, never in the FOC loop.
  const bool isA = motor == &motorA;
  if (!isA && motor != &motorB) return;
  InlineCurrentSense& sense = isA ? currentSenseA : currentSenseB;
  MT6701SSI& sensor = isA ? sensorA : sensorB;
  PhaseCurrent_s phase = sense.getPhaseCurrents();
  Serial.print(isA ? "DIAG A " : "DIAG B "); Serial.print(stage);
  Serial.print(" us="); Serial.print(micros());
  Serial.print(" angle="); Serial.print(sensor.getAngle(), 6);
  Serial.print(" nSLEEP="); Serial.print(digitalRead(isA ? PIN_A_SLEEP : PIN_B_SLEEP));
  Serial.print(" nFAULT="); Serial.print(digitalRead(isA ? PIN_A_FAULT : PIN_B_FAULT));
  Serial.print(" iu="); Serial.print(phase.a, 5);
  Serial.print(" iv="); Serial.print(phase.b, 5);
  Serial.print(" adc_u="); Serial.print(analogRead(isA ? PIN_A_CURRENT_U : PIN_B_CURRENT_U));
  Serial.print(" adc_v="); Serial.println(analogRead(isA ? PIN_A_CURRENT_V : PIN_B_CURRENT_V));
#endif
}

void setupDriver(BLDCDriver3PWM& driver) {
  driver.voltage_power_supply = POWER_SUPPLY_VOLTAGE;
  driver.voltage_limit = Vfoc;
  driver.pwm_frequency = PWM_FREQUENCY;
  driver.enable_active_high = true;
  driver.init();
}


bool setupMotor(BLDCMotor& motor,
                BLDCDriver3PWM& driver,
                MT6701SSI& sensor,
                InlineCurrentSense& currentSense,
                float maxVel,
                const float velocityPid[3],
                const float positionPid[3],
                const float currentPid[3]) {
  const char axis = &motor == &motorA ? 'A' : 'B';
  motor.useMonitoring(Serial);
  Serial.print(axis); Serial.println(" init: driver/current-sense/sensor alignment");
  if (!driver.initialized) {
    Serial.print(axis); Serial.println(" ERR, DRIVER_INIT_FAILED");
    sleepAxis(axis);
    return false;
  }
  motor.linkDriver(&driver);
  motor.linkSensor(&sensor);
  currentSense.linkDriver(&driver);
  if (!currentSense.init()) {
    Serial.print(axis); Serial.println(" ERR, CURRENT_SENSE_INIT_FAILED (before sensor scan)");
    sleepAxis(axis);
    return false;
  }
  Serial.print(axis); Serial.print(" current sense initialized, skip_align=");
  Serial.println(currentSense.skip_align);
  motor.linkCurrentSense(&currentSense);

  motor.voltage_limit = Vfoc;
  motor.velocity_limit = maxVel;

  motor.controller = MotionControlType::velocity;
  motor.torque_controller = TorqueControlType::foc_current;
  const float axisIfoc = axis == 'A' ? IfocA : IfocB;
  motor.current_limit = axisIfoc;
  motor.foc_modulation = FOCModulationType::SinePWM;

  motor.PID_velocity.P = velocityPid[0];
  motor.PID_velocity.I = velocityPid[1];
  motor.PID_velocity.D = velocityPid[2];
  motor.PID_velocity.limit = axisIfoc;
  motor.PID_velocity.output_ramp = 100.0f;

  motor.PID_angle.P = positionPid[0];
  motor.PID_angle.I = positionPid[1];
  motor.PID_angle.D = positionPid[2];
  motor.PID_angle.output_ramp = 100.0f;
  motor.PID_angle.limit = maxVel;

  motor.LPF_velocity.Tf = 0.02f;

  motor.PID_current_q.P = currentPid[0];
  motor.PID_current_q.I = currentPid[1];
  motor.PID_current_q.D = currentPid[2];
  motor.PID_current_q.limit = Vfoc;
  motor.PID_current_d.P = currentPid[0];
  motor.PID_current_d.I = currentPid[1];
  motor.PID_current_d.D = currentPid[2];
  motor.PID_current_d.limit = Vfoc;
  motor.LPF_current_q.Tf = CURRENT_LPF_TF;
  motor.LPF_current_d.Tf = CURRENT_LPF_TF;

  // Enable SimpleFOC initialization/error diagnostics (MOT: / ERR-MOT:).
  // Serial TX is configured as non-blocking in setup(), so an unopened USB
  // CDC terminal must not hold the motor-control startup path here.
  motor.useMonitoring(Serial);

  int initOk = motor.init();
#if INIT_DIAGNOSTIC_ONLY == 2
  sleepAxis(axis);
  Serial.print(axis); Serial.println(" ADC_ONLY: sensor alignment suppressed; bridge asleep");
  return false;
#endif
  int focOk = 0;
  if (initOk) {
    UpperCurrentSense& sense = axis == 'A' ? currentSenseA : currentSenseB;
    digitalWrite(axis == 'A' ? PIN_A_SLEEP : PIN_B_SLEEP, HIGH);
    delay(10);
    driver.setPwm(driver.voltage_limit / 2, driver.voltage_limit / 2, driver.voltage_limit / 2);
    delay(2);
    const bool zeroOk = sense.checkZeroCurrent();
    driver.setPwm(0, 0, 0);
    if (!zeroOk) {
      sleepAxis(axis);
      Serial.print(axis); Serial.print(" ERR, CURRENT_SENSE_"); Serial.println(sense.faultText());
      return false;
    }
    // SimpleFOC expects a continuous angle while checking sensor direction
    // and pole pairs. Encoder coordinates stay continuous after initFOC.
    sensor.setCalibrationUnwrap(true);
    Serial.println("ENC: calibration unwrap ON");
    const bool checkPolePairs = motor.sensor_direction == Direction::UNKNOWN;
    focOk = motor.initFOC();
    if (checkPolePairs && !motor.pp_check_result) {
      focOk = 0;
      motor.motor_status = FOCMotorStatus::motor_calib_failed;
      motor.sensor_direction = Direction::UNKNOWN;
      motor.zero_electric_angle = NOT_SET;
      Serial.print(axis); Serial.println(" ERR, POLE_PAIR_ALIGNMENT_FAILED");
    }
    if (!sense.healthy()) focOk = 0;
    sensor.setCalibrationUnwrap(false);
    Serial.println("ENC: continuous tracking retained");
  }
  Serial.print(axis); Serial.print(" init result: motor=");
  Serial.print(initOk); Serial.print(", foc="); Serial.print(focOk);
  Serial.print(", direction="); Serial.print((int)motor.sensor_direction);
  Serial.print(", electrical_zero="); Serial.println(motor.zero_electric_angle, 6);
  // Successful calibration follows Upper2.0. A failed axis must be powered down.
  if (!initOk || !focOk) sleepAxis(axis);
  return initOk && focOk;
}

String getCurrentDiagnosticInfo() {
  String msg;
  for (char axis : {'A', 'B'}) {
    UpperCurrentSense& sense = axis == 'A' ? currentSenseA : currentSenseB;
    PhaseCurrent_s phase = sense.getPhaseCurrents();
    const int uPin = axis == 'A' ? PIN_A_CURRENT_U : PIN_B_CURRENT_U;
    const int vPin = axis == 'A' ? PIN_A_CURRENT_V : PIN_B_CURRENT_V;
    msg += String(axis) + ": initialized=" + String(sense.initialized);
    msg += ", current_fault=" + String(sense.faultText());
    if (!sense.initialized || !sense.params) { msg += "\n"; continue; }
    msg += ", pins=" + String(sense.pinA) + "/" + String(sense.pinB) + "/" + String(sense.pinC);
    msg += ", offsets=" + String(sense.offset_ia, 6) + "/" + String(sense.offset_ib, 6) + "/" + String(sense.offset_ic, 6);
    msg += ", gains=" + String(sense.gain_a, 4) + "/" + String(sense.gain_b, 4) + "/" + String(sense.gain_c, 4);
    msg += ", foc_vu=" + String(_readADCVoltageInline(uPin, sense.params), 6);
    msg += ", foc_vv=" + String(_readADCVoltageInline(vPin, sense.params), 6);
    msg += ", api_u=" + String(analogRead(uPin));
    msg += ", api_v=" + String(analogRead(vPin));
    msg += ", ia=" + String(phase.a, 6) + ", ib=" + String(phase.b, 6) + ", ic=" + String(phase.c, 6) + "\n";
  }
  return msg;
}

String testCurrentZeroVector() {
#if INIT_DIAGNOSTIC_ONLY == 2
  sleepAllAxis();
  String msg = "OFF\n" + getCurrentDiagnosticInfo();
  driverB.setPwm(0, 0, 0);
  digitalWrite(PIN_B_SLEEP, HIGH);
  delay(10);
  msg += "B_ALL_LOW\n" + getCurrentDiagnosticInfo();
  driverB.setPwm(POWER_SUPPLY_VOLTAGE / 2, POWER_SUPPLY_VOLTAGE / 2, POWER_SUPPLY_VOLTAGE / 2);
  gpio_input_enable((gpio_num_t)PIN_B_U);
  gpio_input_enable((gpio_num_t)PIN_B_V);
  gpio_input_enable((gpio_num_t)PIN_B_W);
  uint32_t histogram[8] = {};
  const uint32_t sampleStart = micros();
  while ((uint32_t)(micros() - sampleStart) < 2000) {
    histogram[(REG_READ(GPIO_IN_REG) >> PIN_B_U) & 7]++;
  }
  msg += "B_PWM_MASK_COUNTS=";
  for (int mask = 0; mask < 8; ++mask) msg += String(histogram[mask]) + ",";
  msg += "\n";
  delay(15);
  msg += "B_EQUAL_PWM\n" + getCurrentDiagnosticInfo();
  sleepAllAxis();
  delay(10);
  msg += "OFF_AGAIN\n" + getCurrentDiagnosticInfo();
  return msg;
#else
  return "ERR, ADC_TEST_REQUIRES_ADC_ONLY_BUILD";
#endif
}

String startCurrentVoltageTest(bool pwmTest) {
#if INIT_DIAGNOSTIC_ONLY == 2
  sleepAllAxis();
  if (!currentSenseB.healthy()) return "ERR, CURRENT_SENSE_INVALID";
  if (driverB.voltage_limit < driverB.voltage_power_supply) return "ERR, DC_TEST_REQUIRES_FULL_BUS_VF";
  const float commonVoltage = driverB.voltage_power_supply * (pwmTest ? 0.5f : 1.0f);
  driverB.setPwm(commonVoltage, commonVoltage, commonVoltage);
  gpio_input_enable((gpio_num_t)PIN_B_U);
  gpio_input_enable((gpio_num_t)PIN_B_V);
  gpio_input_enable((gpio_num_t)PIN_B_W);
  delay(2);
  if (!pwmTest && ((REG_READ(GPIO_IN_REG) >> PIN_B_U) & 7) != 7) {
    sleepAllAxis();
    return "ERR, B_DC_INPUTS_NOT_ALL_HIGH";
  }
  digitalWrite(PIN_B_SLEEP, HIGH);
  delay(2);
  if (!currentSenseB.checkZeroCurrent() || digitalRead(PIN_B_FAULT) == LOW) {
    sleepAllAxis();
    return String("ERR, B_DC_TEST_ABORTED,") + currentSenseB.faultText();
  }
  currentVoltageTestUntil = millis() + 120000UL;
  return pwmTest ? "B_PWM_50_ACTIVE_120S: measure U/V/W to GND; FD stops immediately" :
                   "B_DC_HIGH_ACTIVE_120S: measure U/V/W to GND; FD stops immediately";
#else
  (void)pwmTest;
  return "ERR, ADC_TEST_REQUIRES_ADC_ONLY_BUILD";
#endif
}

void handleCurrentDiagnostics() {
  if (!currentVoltageTestUntil) return;
  const bool timedOut = (int32_t)(millis() - currentVoltageTestUntil) >= 0;
  if (timedOut || !currentSenseB.checkZeroCurrent() || digitalRead(PIN_B_FAULT) == LOW ||
      digitalRead(PIN_B_SLEEP) == LOW) {
    currentVoltageTestUntil = 0;
    sleepAllAxis();
    broadcastMsg("B_VOLTAGE_TEST_STOPPED: both bridges asleep");
  }
}

float getMitRawVelocity(char axis) {
  // loopFOC has already refreshed the encoder. Keep MIT derivative feedback
  // independent of shaftVelocity(), which advances the velocity PID's LPF.
  return axis == 'A' ? motorA.sensor_direction * sensorA.getVelocity()
                     : motorB.sensor_direction * sensorB.getVelocity();
}

void runAxisControl(BLDCMotor& motor,
                    bool axisSleep,
                    uint8_t axisMode,
                    float velocityTarget,
                    float absolutePositionTarget,
                    float torqueCurrentTarget) {
  if (axisSleep || systemProtected) {
    // Continue tracking manual rotations while the power stage is disabled.
    if (&motor == &motorA) sensorA.update();
    else sensorB.update();
    return;
  }

  UpperCurrentSense& sense = &motor == &motorA ? currentSenseA : currentSenseB;
  if (sense.healthy()) motor.loopFOC();
  if (!sense.healthy()) {
    sleepAllAxis();
    broadcastMsg(String("ERR, CURRENT_SENSE_") + (&motor == &motorA ? "A," : "B,") + sense.faultText());
    return;
  }

  const bool isA = &motor == &motorA;
  const float position = isA ? getRelativePosA() : getRelativePosB();
  const float lower = isA ? aMinPos : bMinPos;
  const float upper = isA ? aMaxPos : bMaxPos;
  const float demand = axisMode == AXIS_MODE_MIT ? getMitDemand(motor) :
      (axisMode == AXIS_MODE_VELOCITY ? velocityTarget : torqueCurrentTarget);
  static bool limitedA = false;
  static bool limitedB = false;
  bool& wasLimited = isA ? limitedA : limitedB;
  // A software travel limit is not a hard mechanical stop. At/beyond a limit,
  // replace an outward velocity/torque demand with position holding/braking.
  if (position > upper || position < lower ||
      (axisMode != AXIS_MODE_POSITION &&
       zerohero::outwardAtLimit(position, demand, lower, upper))) {
    const float boundary = zerohero::boundedPosition(position, lower, upper);
    if (!wasLimited) {
      motor.PID_angle.reset();
      motor.PID_velocity.reset();
    }
    wasLimited = true;
    motor.updateMotionControlType(MotionControlType::angle);
    motor.move(isA ? getAbsoluteTargetA(boundary) : getAbsoluteTargetB(boundary));
    return;
  }
  wasLimited = false;

  if (axisMode == AXIS_MODE_MIT) {
    motor.updateMotionControlType(MotionControlType::torque);
    runMitControl(motor);
  } else if (axisMode == AXIS_MODE_VELOCITY) {
    motor.updateMotionControlType(MotionControlType::velocity);
    motor.move(velocityTarget);
  } else if (axisMode == AXIS_MODE_TORQUE) {
    motor.updateMotionControlType(MotionControlType::torque);
    motor.move(torqueCurrentTarget);
  } else {
    motor.updateMotionControlType(MotionControlType::angle);
    // Continuous target: +2PI, zero, and -2PI are three distinct positions.
    motor.move(absolutePositionTarget);
  }
}


void setAxisTorqueCurrent(char axis, float value, uint8_t source) {
  if (!isfinite(value)) {
    sendReply(source, "ERR, NONFINITE_COMMAND");
    return;
  }
  // FOC current mode: move() receives the requested q-axis current in A.
  float cap = axis == 'A' ? IfocA : IfocB;
  float iq = constrain(value, -cap, cap);

  resetMitAxis(axis); // Serial commands take ownership and restore nominal limits.
  if (axis == 'A') {
    modeA = AXIS_MODE_TORQUE;
    motorA.updateCurrentLimit(IfocA);
    motorA.updateTorqueControlType(TorqueControlType::foc_current);
    motorA.updateMotionControlType(MotionControlType::torque);
    targetIqA = iq;
    motorA.target = targetIqA;
    sendReply(source, "OK, TA=" + String(targetIqA, 4));
  } else if (axis == 'B') {
    modeB = AXIS_MODE_TORQUE;
    motorB.updateCurrentLimit(IfocB);
    motorB.updateTorqueControlType(TorqueControlType::foc_current);
    motorB.updateMotionControlType(MotionControlType::torque);
    targetIqB = iq;
    motorB.target = targetIqB;
    sendReply(source, "OK, TB=" + String(targetIqB, 4));
  } else {
    sendReply(source, "ERR, UNKNOWN_AXIS");
  }
}


void setAxisVelocity(char axis, float value, uint8_t source) {
  if ((axis == 'A' && sleepA) || (axis == 'B' && sleepB)) {
    sendReply(source, "ERR, UNWAKENED");
    return;
  }
  if (!isfinite(value)) {
    sendReply(source, "ERR, NONFINITE_COMMAND");
    return;
  }
  resetMitAxis(axis); // Serial commands take ownership and restore nominal limits.
  if (axis == 'A') {
    modeA = AXIS_MODE_VELOCITY;
    motorA.updateTorqueControlType(TorqueControlType::foc_current);
    motorA.controller = MotionControlType::velocity;
    targetIqA = 0.0f;
    targetVelA = constrain(value, -aMaxVel, aMaxVel);
    motorA.target = targetVelA;
    sendReply(source, "OK, VA=" + String(targetVelA, 4));
  } else if (axis == 'B') {
    modeB = AXIS_MODE_VELOCITY;
    motorB.updateTorqueControlType(TorqueControlType::foc_current);
    motorB.controller = MotionControlType::velocity;
    targetIqB = 0.0f;
    targetVelB = constrain(value, -bMaxVel, bMaxVel);
    motorB.target = targetVelB;
    sendReply(source, "OK, VB=" + String(targetVelB, 4));
  } else {
    sendReply(source, "ERR, UNKNOWN_AXIS");
  }
}


static void enterPositionMode(BLDCMotor& motor, uint8_t& axisMode) {
  bool modeChanged =
      axisMode != AXIS_MODE_POSITION ||
      motor.controller != MotionControlType::angle;

  motor.updateTorqueControlType(TorqueControlType::foc_current);
  motor.updateMotionControlType(MotionControlType::angle);
  axisMode = AXIS_MODE_POSITION;

  if (modeChanged) {
    motor.PID_angle.reset();
    motor.PID_velocity.reset();
  }
}


void setAxisPosition(char axis, float value, uint8_t source) {
  if (!isfinite(value)) {
    sendReply(source, "ERR, NONFINITE_POSITION");
    return;
  }
  resetMitAxis(axis); // Serial commands take ownership and restore nominal limits.
  if (axis == 'A') {
    enterPositionMode(motorA, modeA);
    targetIqA = 0.0f;
    targetPosA = constrain(value, aMinPos, aMaxPos);
    motorA.target = getAbsoluteTargetA(targetPosA);
    sendReply(source, "OK, PA=" + String(targetPosA, 4));
  } else if (axis == 'B') {
    enterPositionMode(motorB, modeB);
    targetIqB = 0.0f;
    targetPosB = constrain(value, bMinPos, bMaxPos);
    motorB.target = getAbsoluteTargetB(targetPosB);
    sendReply(source, "OK, PB=" + String(targetPosB, 4));
  } else {
    sendReply(source, "ERR, UNKNOWN_AXIS");
  }
}


void setAxisDisplacement(char axis, float value, uint8_t source) {
  if (!isfinite(value)) {
    sendReply(source, "ERR, NONFINITE_POSITION");
    return;
  }
  resetMitAxis(axis); // Serial commands take ownership and restore nominal limits.
  if (axis == 'A') {
    enterPositionMode(motorA, modeA);
    targetIqA = 0.0f;
    targetPosA = zerohero::boundedPosition(getRelativePosA() + value, aMinPos, aMaxPos);
    motorA.target = getAbsoluteTargetA(targetPosA);
    sendReply(source, "OK, PA=" + String(targetPosA, 4));
  } else if (axis == 'B') {
    enterPositionMode(motorB, modeB);
    targetIqB = 0.0f;
    targetPosB = zerohero::boundedPosition(getRelativePosB() + value, bMinPos, bMaxPos);
    motorB.target = getAbsoluteTargetB(targetPosB);
    sendReply(source, "OK, PB=" + String(targetPosB, 4));
  } else {
    sendReply(source, "ERR, UNKNOWN_AXIS");
  }
}


void allTargetZero(uint8_t source) {
  targetPosA = 0.0f;
  targetPosB = 0.0f;
  resetMitAxis('A');
  resetMitAxis('B');
  targetIqA = 0.0f;
  targetIqB = 0.0f;

  enterPositionMode(motorA, modeA);
  enterPositionMode(motorB, modeB);

  motorA.target = getAbsoluteTargetA(0.0f);
  motorB.target = getAbsoluteTargetB(0.0f);

  sendReply(source, "OK, ALL0");
}

// Recalibrate without restarting communications or resetting continuous turns.
bool reinitializeMotors() {
  sleepAllAxis();
  const float bus = readVonVoltage();
  if (!isfinite(bus) || bus < VON_MIN || bus > VON_MAX) return false;
  motorA.sensor_direction = Direction::UNKNOWN;
  motorB.sensor_direction = Direction::UNKNOWN;
  motorA.zero_electric_angle = NOT_SET;
  motorB.zero_electric_angle = NOT_SET;
  currentSenseA.pinA = PIN_A_CURRENT_U; currentSenseA.pinB = PIN_A_CURRENT_V;
  currentSenseB.pinA = PIN_B_CURRENT_U; currentSenseB.pinB = PIN_B_CURRENT_V;
  currentSenseA.pinC = currentSenseB.pinC = NOT_SET;
  currentSenseA.gain_a = currentSenseA.gain_b = currentSenseA.gain_c = 1.0f / (CURRENT_SHUNT_RESISTANCE * CURRENT_SENSE_GAIN);
  currentSenseB.gain_a = currentSenseB.gain_b = currentSenseB.gain_c = 1.0f / (CURRENT_SHUNT_RESISTANCE * CURRENT_SENSE_GAIN);
  currentSenseA.skip_align = currentSenseB.skip_align = false;
  motorA.voltage_sensor_align = MOTOR_A_ALIGN_VOLTAGE;
  bool a = setupMotor(motorA, driverA, sensorA, currentSenseA, aMaxVel,
      A_VELOCITY_PID_DEFAULT, A_POSITION_PID_DEFAULT, A_CURRENT_PID_DEFAULT);
  sleepAxis('A');
  bool b = setupMotor(motorB, driverB, sensorB, currentSenseB, bMaxVel,
      B_VELOCITY_PID_DEFAULT, B_POSITION_PID_DEFAULT, B_CURRENT_PID_DEFAULT);
  sleepAllAxis();
  loadPidValuesFromFlash();
  modeA = modeB = AXIS_MODE_POSITION;
  if (!a || !b) return false;
  return wakeAllAxis(); // Hold current positions; do not queue homing.
}

// Same phase reconstruction as CUR?. NaN explicitly marks unavailable samples.
float getAxisPhaseCurrent(char axis, uint8_t phaseIndex) {
  if ((axis != 'A' && axis != 'B') || phaseIndex > 2) return NAN;
  UpperCurrentSense& sense = axis == 'A' ? currentSenseA : currentSenseB;
  if (!sense.initialized || !sense.params || !sense.healthy()) return NAN;
  PhaseCurrent_s phase = sense.getPhaseCurrents();
  if (!sense.healthy()) return NAN;
  if (phaseIndex == 0) return _isset(sense.pinA) ? phase.a : -phase.b - phase.c;
  if (phaseIndex == 1) return _isset(sense.pinB) ? phase.b : -phase.a - phase.c;
  return _isset(sense.pinC) ? phase.c : -phase.a - phase.b;
}

// RID60 standard register reply: node LE, READ, RID, U/V int16 LE.
void sendCompactCurrent(char axis) {
  UpperCurrentSense& sense = axis == 'A' ? currentSenseA : currentSenseB;
  uint16_t u = 0x8000, v = 0x8000; // Reserved unavailable code, never a valid sample.
  if (sense.initialized && sense.params && sense.healthy()) {
    PhaseCurrent_s phase = sense.getPhaseCurrents();
    if (sense.healthy()) {
      float iu = _isset(sense.pinA) ? phase.a : -phase.b-phase.c;
      float iv = _isset(sense.pinB) ? phase.b : -phase.a-phase.c;
      u = UpperMit::encodeCurrent(iu); v = UpperMit::encodeCurrent(iv);
    }
  }
  const uint16_t node = axis == 'A' ? CAN_A_CONTROL_ID : CAN_B_CONTROL_ID;
  uint8_t data[8] = {uint8_t(node), uint8_t(node>>8), UpperMit::Read, 0x60,
                     uint8_t(u), uint8_t(u>>8), uint8_t(v), uint8_t(v>>8)};
  canSendFrame(axis == 'A' ? CAN_A_FEEDBACK_ID : CAN_B_FEEDBACK_ID, data, 8);
}
