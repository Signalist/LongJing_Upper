#include "Globals.h"
#include "DamiaoProtocol.h"
#include "MitVelocityFilter.h"

static UpperMit::Command mitCommands[2] = {};
static bool mitEnabled[2] = {false, false};
static bool dampingActive[2] = {false, false};
static MitVelocityFilter mitVelocity[2];
static float dampingKd[2] = {0.01f, 0.0025f};
// RID 10 follows DM_CAN.Control_Type; independent of serial control modes.
static uint8_t damiaoMode[2] = {1, 1};
static bool damiaoSavePending = false;
static float mitRanges[2][3] = {{12.5f,30.0f,10.0f},{12.5f,30.0f,10.0f}};

struct MitTraceSample { uint32_t us; float p, rawV, pidV, nextIq, measuredIq; };
static MitTraceSample mitTrace[256];
static unsigned mitTraceCount = 0;
static bool mitTraceArmed = false;

void loadDamiaoConfig() {
  const char* keys[2][3] = {{"dm_pm_a","dm_vm_a","dm_tm_a"},{"dm_pm_b","dm_vm_b","dm_tm_b"}};
  for (unsigned a=0;a<2;++a) for (unsigned r=0;r<3;++r) {
    float value=zeroPrefs.getFloat(keys[a][r],mitRanges[a][r]);
    if (isfinite(value) && value>0 && value<=1000000.0f) mitRanges[a][r]=value;
  }
  float positionLimit = zeroPrefs.getFloat("dm_pos_a", A_MAX_POS);
  if (!isnan(positionLimit) && positionLimit > 0) {
    aMaxPos = positionLimit; aMinPos = -positionLimit;
  }
  float positionB = zeroPrefs.getFloat("dm_pos_b", B_MAX_POS);
  if (!isnan(positionB) && positionB > 0) { bMaxPos = positionB; bMinPos = -positionB; }
  float a = zeroPrefs.getFloat("dm_vel_a", A_MAX_VEL);
  float b = zeroPrefs.getFloat("dm_vel_b", B_MAX_VEL);
  aMaxVel = isfinite(a) && a > 0 ? a : A_MAX_VEL;
  bMaxVel = isfinite(b) && b > 0 ? b : B_MAX_VEL;
  for (unsigned i = 0; i < 2; ++i) {
    uint8_t mode = zeroPrefs.getUChar(i == 0 ? "dm_mode_a" : "dm_mode_b", 1);
    damiaoMode[i] = mode >= 1 && mode <= 4 ? mode : 1;
    const float defaultKd = i == 0 ? 0.01f : 0.0025f;
    float kd = zeroPrefs.getFloat(i == 0 ? "dm_kd_a" : "dm_kd_b", defaultKd);
    dampingKd[i] = isfinite(kd) && kd >= 0 && kd <= 5 ? kd : defaultKd;
  }
}

void saveDamiaoConfig() {
  const char* keys[2][3] = {{"dm_pm_a","dm_vm_a","dm_tm_a"},{"dm_pm_b","dm_vm_b","dm_tm_b"}};
  for (unsigned a=0;a<2;++a) for (unsigned r=0;r<3;++r)
    zeroPrefs.putFloat(keys[a][r],mitRanges[a][r]);
  zeroPrefs.putFloat("dm_kd_a", dampingKd[0]);
  zeroPrefs.putFloat("dm_kd_b", dampingKd[1]);
  zeroPrefs.putFloat("dm_pos_a", aMaxPos);
  zeroPrefs.putFloat("dm_pos_b", bMaxPos);
  zeroPrefs.putFloat("dm_vel_a", aMaxVel);
  zeroPrefs.putFloat("dm_vel_b", bMaxVel);
  zeroPrefs.putUChar("dm_mode_a", damiaoMode[0]);
  zeroPrefs.putUChar("dm_mode_b", damiaoMode[1]);
}

void serviceDamiaoPersistence() {
  // Match Upper2.0: commit synchronously in the command handler, even
  // while the peer axis runs. No implicit sleep/wake of the peer axis.
  if (!damiaoSavePending) return;
  saveZeroOffsetsToFlash();
  saveDamiaoConfig();
  damiaoSavePending = false;
}

static int mitAxisIndex(char axis) {
  return axis == 'A' ? 0 : axis == 'B' ? 1 : -1;
}

static char mitAxisFromSlave(uint16_t slave) {
  if (slave == CAN_A_CONTROL_ID) return 'A';
  if (slave == CAN_B_CONTROL_ID) return 'B';
  return 0;
}

void resetMitAxis(char axis) {
  int index = mitAxisIndex(axis);
  if (index < 0) return;
  mitCommands[index] = {};
  mitEnabled[index] = false;
  dampingActive[index] = false;
  mitVelocity[index].reset();
  BLDCMotor& motor = index == 0 ? motorA : motorB;
  motor.updateCurrentLimit(index == 0 ? IfocA : IfocB);
  motor.updateVelocityLimit(index == 0 ? aMaxVel : bMaxVel);
  if ((index == 0 ? modeA : modeB) == AXIS_MODE_MIT) {
    (index == 0 ? targetIqA : targetIqB) = 0;
    motor.target = 0;
    motor.current_sp = 0;
  }
}

void stopCanMitAxes() {
  if (mitEnabled[0]) sleepAxis('A');
  if (mitEnabled[1]) sleepAxis('B');
  resetMitAxis('A');
  resetMitAxis('B');
}

void setAxisMitCommand(char axis, float p, float v, float kp, float kd, float torque) {
  if (mitAxisIndex(axis) < 0 || !isfinite(p) || !isfinite(v) ||
      !isfinite(kp) || !isfinite(kd) || !isfinite(torque)) return;
  BLDCMotor& motor = axis == 'A' ? motorA : motorB;
  uint8_t& mode = axis == 'A' ? modeA : modeB;
  float maxVelocity = axis == 'A' ? aMaxVel : bMaxVel;
  const float lower = axis == 'A' ? aMinPos : bMinPos;
  const float upper = axis == 'A' ? aMaxPos : bMaxPos;
  mitCommands[axis == 'A' ? 0 : 1] = {
      zerohero::boundedPosition(p, lower, upper),
      constrain(v, -maxVelocity, maxVelocity), constrain(kp, 0.0f, 500.0f),
      constrain(kd, 0.0f, 5.0f), constrain(torque, -mitRanges[mitAxisIndex(axis)][2], mitRanges[mitAxisIndex(axis)][2])};
  mode = AXIS_MODE_MIT;
  motor.updateTorqueControlType(TorqueControlType::foc_current);
  motor.updateMotionControlType(MotionControlType::torque);
}

float getMitDemand(BLDCMotor& motor) {
  bool isA = &motor == &motorA;
  float kt = isA ? MOTOR_A_TORQUE_CONSTANT : MOTOR_B_TORQUE_CONSTANT;
  float position = isA ? getRelativePosA() : getRelativePosB();
  const float velocity = mitVelocity[isA ? 0 : 1].update(
      getMitRawVelocity(isA ? 'A' : 'B'), micros());
  return UpperMit::current(mitCommands[isA ? 0 : 1], position,
                           velocity, kt, isA ? IfocA : IfocB);
}

void runMitControl(BLDCMotor& motor) {
  bool isA = &motor == &motorA;
  float iq = getMitDemand(motor);
  if (!mitEnabled[isA ? 0 : 1]) iq = 0;
  if (isA) targetIqA = iq;
  else targetIqB = iq;
  motor.move(iq);
  if (!isA && mitTraceArmed) {
    uint32_t now=micros();
    if (!mitTraceCount || uint32_t(now-mitTrace[mitTraceCount-1].us)>=1000) {
      // No I/O or ADC reads here. Actual current precedes this new setpoint.
      mitTrace[mitTraceCount++]={now,getRelativePosB(),getMitRawVelocity('B'),
                                motor.shaft_velocity,iq,motor.current.q};
      if (mitTraceCount==256) mitTraceArmed=false;
    }
  }
}

static void sendMitFeedback(char axis) {
  BLDCMotor& motor = axis == 'A' ? motorA : motorB;
  bool ready = motor.motor_status == FOCMotorStatus::motor_ready;
  uint8_t data[8];
  float pos = ready ? (axis == 'A' ? getRelativePosA() : getRelativePosB()) : 0;
  float kt = axis == 'A' ? MOTOR_A_TORQUE_CONSTANT : MOTOR_B_TORQUE_CONSTANT;
  uint8_t slave = axis == 'A' ? CAN_A_CONTROL_ID : CAN_B_CONTROL_ID;
  bool asleep = axis == 'A' ? sleepA : sleepB;
  UpperMit::feedback(data, slave, ready && !asleep && !systemProtected,
                     pos, ready ? motor.shaftVelocity() : 0,
                     ready && !asleep ? motor.current.q * kt : 0,
                     mitRanges[mitAxisIndex(axis)][0], mitRanges[mitAxisIndex(axis)][1], mitRanges[mitAxisIndex(axis)][2]);
  if (ready && !asleep && !systemProtected && dampingActive[mitAxisIndex(axis)])
    data[0] = 0x20 | (slave & 15);
  canSendFrame(axis == 'A' ? CAN_A_FEEDBACK_ID : CAN_B_FEEDBACK_ID, data, 8);
}

static void sendMitParameter(char axis, uint8_t operation, uint8_t rid) {
  uint16_t slave = axis == 'A' ? CAN_A_CONTROL_ID : CAN_B_CONTROL_ID;
  uint32_t master = axis == 'A' ? CAN_A_FEEDBACK_ID : CAN_B_FEEDBACK_ID;
  uint8_t data[8] = {uint8_t(slave), uint8_t(slave >> 8), operation, rid, 0, 0, 0, 0};
  uint32_t integer = 0;
  float real = 0;
  bool integerType = true;
  switch (rid) {
    // Upper read-only extensions. RID65 is IF in amperes; RID03 is unsupported.
    case 0x66: real = dampingKd[mitAxisIndex(axis)]; integerType = false; break;
    case 0x70: case 0x71: case 0x72: case 0x73: case 0x74: case 0x75:
      real = getAxisPidGain(axis, rid); integerType = false; break;
    case 0x65: real = axis == 'A' ? IfocA : IfocB; integerType = false; break;
    case 0x06: real = axis == 'A' ? aMaxVel : bMaxVel; integerType = false; break;
    case 0x60: sendCompactCurrent(axis); return;
    case 0x63: real = axis == 'A' ? aMaxPos : bMaxPos; integerType = false; break;

    case 7: integer = master; break;
    case 8: integer = slave; break;
    case 10: integer = damiaoMode[mitAxisIndex(axis)]; break;
    case 21: real = mitRanges[mitAxisIndex(axis)][0]; integerType = false; break;
    case 22: real = mitRanges[mitAxisIndex(axis)][1]; integerType = false; break;
    case 23: real = mitRanges[mitAxisIndex(axis)][2]; integerType = false; break;
    default: return; // Do not acknowledge unsupported registers.
  }
  if (!integerType) memcpy(&integer, &real, sizeof(integer));
  for (unsigned i = 0; i < 4; ++i) data[4 + i] = integer >> (i * 8);
  canSendFrame(master, data, 8);
}

// true means the ID belonged to this protocol (including rejected payloads).
bool handleMitFrame(uint32_t id, const uint8_t* data, uint8_t dlc) {
  char axis = 0;
  if ((id & 0x7f0U) == 0x700U || (id & 0x7f0U) == 0x720U) {
    axis = mitAxisFromSlave(uint16_t(id & 15));
    if (!axis || id > 0x7ff) return false;
    if (dlc != 8 || data[0] || data[1]) return true;
    const float p = UpperMit::halfLe(data + 2);
    const float i = UpperMit::halfLe(data + 4);
    const float d = UpperMit::halfLe(data + 6);
    // Validate the entire group before changing any coefficient.
    if (!isfinite(p) || !isfinite(i) || !isfinite(d) || p < 0 || i < 0 || d < 0)
      return true;
    const uint8_t rid = (id & 0x7f0U) == 0x700U ? 0x73 : 0x70;
    markCommunicationActivity();
    setAxisPidGain(axis, rid, p);
    setAxisPidGain(axis, rid + 1, i);
    setAxisPidGain(axis, rid + 2, d);
    sendMitFeedback(axis);
    return true;
  }
  if (id == UpperMit::ParameterId) {
    if (dlc != 8) return true;
    uint16_t slave = uint16_t(data[0]) | (uint16_t(data[1]) << 8);
    axis = mitAxisFromSlave(slave);
    if (!axis) return true;
    markCommunicationActivity();
    if (data[2] == UpperMit::Refresh) sendMitFeedback(axis);
    else if (data[2] == UpperMit::Read) sendMitParameter(axis, UpperMit::Read, data[3]);
    else if (data[2] == UpperMit::Write && data[3]>=21 && data[3]<=23) {
      float requested; memcpy(&requested,data+4,sizeof(requested));
      float& range=mitRanges[mitAxisIndex(axis)][data[3]-21];
      if (isfinite(requested) && requested>0 && requested<=1000000.0f && requested!=range) {
        sleepAxis(axis);
        resetMitAxis(axis);
        range=requested;
      }
      sendMitParameter(axis,UpperMit::Write,data[3]);
    }
    else if (data[2] == UpperMit::Write && data[3] == 10) {
      const uint32_t requested = uint32_t(data[4]) | (uint32_t(data[5]) << 8) |
          (uint32_t(data[6]) << 16) | (uint32_t(data[7]) << 24);
      const int index = mitAxisIndex(axis);
      if (requested >= 1 && requested <= 4 && requested != damiaoMode[index]) {
        // Match host switchControlMode without requiring a second-axis stop.
        // A mode change invalidates old targets and requires a fresh FC.
        sleepAxis(axis);
        damiaoMode[index] = uint8_t(requested);
      }
      sendMitParameter(axis, UpperMit::Write, 10);
    } else if (data[2] == UpperMit::Write && data[3] == 0x06) {
      float requested;
      memcpy(&requested, data + 4, sizeof(requested));
      float& cap = axis == 'A' ? aMaxVel : bMaxVel;
      if (isfinite(requested) && requested > 0 && requested != cap) {
        sleepAxis(axis); // Discard old demands; require FC before resuming CAN motion.
        cap = requested;
        BLDCMotor& motor = axis == 'A' ? motorA : motorB;
        motor.updateVelocityLimit(cap);
      }
      sendMitParameter(axis, UpperMit::Write, 0x06); // Echo actual accepted value.
    } else if (data[2] == UpperMit::Write && data[3] == 0x63) {
      float requested;
      memcpy(&requested, data + 4, sizeof(requested));
      float& upper = axis == 'A' ? aMaxPos : bMaxPos;
      float& lower = axis == 'A' ? aMinPos : bMinPos;
      if (!isnan(requested) && requested > 0 && requested != upper) {
        const float position = axis == 'A' ? getRelativePosA() : getRelativePosB();
        if (isfinite(position) && position >= -requested && position <= requested) {
          sleepAxis(axis);
          upper = requested; lower = -requested;
          float& target = axis == 'A' ? targetPosA : targetPosB;
          target = zerohero::boundedPosition(target, lower, upper);
          BLDCMotor& motor = axis == 'A' ? motorA : motorB;
          motor.target = axis == 'A' ? getAbsoluteTargetA(target) : getAbsoluteTargetB(target);
          motor.PID_angle.reset(); motor.PID_velocity.reset();
        }
      }
      sendMitParameter(axis, UpperMit::Write, 0x63); // Echo actual limits, not rejected request.
    } else if (data[2] == UpperMit::Write && data[3] == 0x65) {
      float requested;
      memcpy(&requested, data + 4, sizeof(requested));
      if (isfinite(requested) && requested >= 0 && requested <= FOC_CURRENT_LIMIT_MAX) {
        (axis == 'A' ? IfocA : IfocB) = requested;
        applyIfoc();
      }
      sendMitParameter(axis, UpperMit::Write, 0x65); // Echo actual value; invalid writes leave it unchanged.
    } else if (data[2] == UpperMit::Write && data[3] == 0x66) {
      float requested; memcpy(&requested, data + 4, 4);
      const int index = mitAxisIndex(axis);
      if (isfinite(requested) && requested >= 0 && requested <= 5 && requested != dampingKd[index]) {
        sleepAxis(axis);
        dampingKd[index] = requested;
      }
      sendMitParameter(axis, UpperMit::Write, 0x66);
    } else if (data[2] == UpperMit::Write && data[3] >= 0x70 && data[3] <= 0x75) {
      float requested; memcpy(&requested, data + 4, 4);
      setAxisPidGain(axis, data[3], requested);
      sendMitParameter(axis, UpperMit::Write, data[3]);
    } else if (data[2] == UpperMit::Save) {
      if (axis == 'A' ? sleepA : sleepB) {
        damiaoSavePending = true;
        if (!saveCanPidValues()) broadcastMsg("ERR, PID_NVS_WRITE_FAILED");
      }
      serviceDamiaoPersistence();
    }
    return true;
  }
  if (id > 0x7ff) return false;
  const uint16_t wireMode = uint16_t(id >> 8) + 1;
  axis = mitAxisFromSlave(uint16_t(id & 0xff));
  if (!axis || wireMode > 4) return false;
  if (dlc != 8) return true;
  markCommunicationActivity();
  int command = UpperMit::special(data);
  const int index = mitAxisIndex(axis);
  if (command == UpperMit::Enable) {
    // Enable starts with zero torque; a stale pre-disable target never resumes.
    setAxisMitCommand(axis, 0, 0, 0, 0, 0);
    resetMitAxis(axis);
    mitEnabled[index] = wakeAxis(axis);
  } else if (command == UpperMit::Damping) {
    // Upper extension: active viscous damping, no position holding or integral.
    setAxisMitCommand(axis, 0, 0, 0, 0, 0);
    mitEnabled[index] = wakeAxis(axis);
    if (mitEnabled[index]) {
      setAxisMitCommand(axis, 0, 0, 0, dampingKd[index], 0);
      dampingActive[index] = true;
    }
  } else if (command == UpperMit::Disable) {
    sleepAxis(axis);
  } else if (command == UpperMit::Home) {
    // Upper-only return-to-home; requires an initialized, awake axis and FC.
    BLDCMotor& motor = axis == 'A' ? motorA : motorB;
    if (mitEnabled[index] && !dampingActive[index] && !(axis == 'A' ? sleepA : sleepB) && !systemProtected &&
        motor.motor_status == FOCMotorStatus::motor_ready) {
      resetMitAxis(axis);
      (axis == 'A' ? modeA : modeB) = AXIS_MODE_POSITION;
      (axis == 'A' ? targetPosA : targetPosB) = 0;
      motor.updateTorqueControlType(TorqueControlType::foc_current);
      motor.updateMotionControlType(MotionControlType::angle);
      motor.target = axis == 'A' ? getAbsoluteTargetA(0) : getAbsoluteTargetB(0);
      motor.PID_angle.reset(); motor.PID_velocity.reset();
    }
  } else if (command == UpperMit::Zero) {
    // Only the addressed axis must be disabled. Persist immediately, as
    // Upper2.0 does; flash I/O briefly blocks the shared control loop.
    if (axis == 'A' ? sleepA : sleepB) {
      setCurrentPositionAsZero(axis, false);
      resetMitAxis(axis);
      damiaoSavePending = true;
      serviceDamiaoPersistence();
    }
  } else if (command == UpperMit::ClearFault) {
    clearFaultLatch();
  } else if (command >= 0) {
    return true; // Reserved all-FF special frames are never motion commands.
  } else {
    // Disabled motors must receive FC before accepting new MIT setpoints.
    BLDCMotor& motor = axis == 'A' ? motorA : motorB;
    if (mitEnabled[index] && !dampingActive[index] && !(axis == 'A' ? sleepA : sleepB) && !systemProtected &&
        motor.motor_status == FOCMotorStatus::motor_ready) {
      if (wireMode == damiaoMode[index]) {
        if (wireMode == 1) {
          UpperMit::Command c = UpperMit::unpack(data, mitRanges[index][0], mitRanges[index][1], mitRanges[index][2]);
          setAxisMitCommand(axis, c.p, c.v, c.kp, c.kd, c.torque);
        } else {
          float first = 0, second = 0;
          memcpy(&first, data, 4);
          memcpy(&second, data + 4, 4);
          if (!isfinite(first) || (wireMode == 2 && !isfinite(second))) return true;
          const bool isA = axis == 'A';
          const float maxVel = isA ? aMaxVel : bMaxVel;
          uint8_t& mode = isA ? modeA : modeB;
          motor.updateTorqueControlType(TorqueControlType::foc_current);
          motor.updateCurrentLimit(isA ? IfocA : IfocB);
          motor.updateVelocityLimit(maxVel);
          const uint8_t nextMode = wireMode == 3 ? AXIS_MODE_VELOCITY : AXIS_MODE_POSITION;
          if (mode != nextMode) {
            motor.PID_angle.reset();
            motor.PID_velocity.reset();
          }
          if (wireMode == 3) {
            mode = AXIS_MODE_VELOCITY;
            (isA ? targetVelA : targetVelB) = constrain(first, -maxVel, maxVel);
            motor.updateMotionControlType(MotionControlType::velocity);
            motor.target = isA ? targetVelA : targetVelB;
          } else {
            // POS_VEL: float32 p + float32 velocity limit, little endian.
            // Torque_Pos: float32 p + uint16(v*100) + uint16(I/Ifoc*10000).
            float velocity = fabsf(second);
            if (wireMode == 4) {
              velocity = float(uint16_t(data[4]) | (uint16_t(data[5]) << 8)) * .01f;
              uint16_t perUnit = uint16_t(data[6]) | (uint16_t(data[7]) << 8);
              motor.updateCurrentLimit((isA ? IfocA : IfocB) * fminf(float(perUnit), 10000.0f) / 10000.0f);
            }
            motor.updateVelocityLimit(fminf(velocity, maxVel));
            mode = AXIS_MODE_POSITION;
            float position = zerohero::boundedPosition(first,
                isA ? aMinPos : bMinPos, isA ? aMaxPos : bMaxPos);
            (isA ? targetPosA : targetPosB) = position;
            motor.updateMotionControlType(MotionControlType::angle);
            motor.target = isA ? getAbsoluteTargetA(position) : getAbsoluteTargetB(position);
          }
        }
      }
    }
  }
  sendMitFeedback(axis);
  return true;
}
