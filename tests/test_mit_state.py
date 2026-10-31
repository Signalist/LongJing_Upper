"""Execute the actual MIT handler with fake motors; never opens hardware."""
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]

FIXTURE = r'''
#include <algorithm>
#include <cassert>
#include <cstring>
#include <cstdint>
#include <string>
using String = std::string;
#include "zerohero_angle.h"
#include "Config.h"
enum class FOCMotorStatus { motor_ready, motor_init_failed };
enum class TorqueControlType { foc_current };
enum class MotionControlType { torque, angle, velocity };
struct PIDController { float P=0, I=0, D=0; void reset() {} };
struct BLDCMotor {
  FOCMotorStatus motor_status = FOCMotorStatus::motor_ready;
  MotionControlType controller = MotionControlType::torque;
  struct { float q = 0; } current;
  float shaft_velocity = 0;
  float p = 0, v = 0, target = 0, current_sp = 0, velocity_limit = 0, current_limit = 0;
  void updateCurrentLimit(float q) { current_limit = q; }
  void updateVelocityLimit(float v) { velocity_limit = v; }
  float shaftAngle() { return p; }
  float shaftVelocity() { return v; }
  void updateTorqueControlType(TorqueControlType) {}
  void updateMotionControlType(MotionControlType mode) { controller = mode; }
  void move(float q) { target = q; }
  void loopFOC() {}
  PIDController PID_angle, PID_velocity;
};
BLDCMotor motorA, motorB;
float getMitRawVelocity(char axis) { return axis == 'A' ? motorA.v : motorB.v; }
// State-machine assertions use settled measurements; filter dynamics have a
// separate deterministic test with 1 ms sampling.
uint32_t micros() { static uint32_t now=0; now+=101000; return now; }
struct { int updates = 0; void update() { ++updates; } } sensorA, sensorB;
struct { float getFloat(const char*,float v) { return v; } void putFloat(const char*,float) {} uint8_t getUChar(const char*, uint8_t v) { return v; } void putUChar(const char*, uint8_t) {} } zeroPrefs;
uint8_t modeA = 1, modeB = 1;
float targetVelA=0, targetVelB=0, targetPosA=0, targetPosB=0;
float homeAOffset = 0, homeBOffset = 0, Ifoc = .5f, targetIqA = 0, targetIqB = 0;
float IfocA=.5f, IfocB=.5f;
float aMaxVel=A_MAX_VEL, bMaxVel=B_MAX_VEL;
float bMinPos=B_MIN_POS, bMaxPos=B_MAX_POS;
float aMinPos = A_MIN_POS, aMaxPos = A_MAX_POS;
float getAbsoluteTargetA(float p) { return p + homeAOffset; }
float getAbsoluteTargetB(float p) { return p + homeBOffset; }
bool sleepA = true, sleepB = true, systemProtected = false;
struct UpperCurrentSense {
  bool good = true;
  bool healthy() { return good; }
  const char* faultText() { return "ADC_SATURATED"; }
} currentSenseA, currentSenseB;
void broadcastMsg(String) {}
uint32_t replyId; uint8_t reply[8]; int replies = 0, saved = 0;
float constrain(float v, float a, float b) { return std::max(a, std::min(v, b)); }
void applyIfoc() { motorA.updateCurrentLimit(IfocA); motorB.updateCurrentLimit(IfocB); }
void markCommunicationActivity() {}
float getRelativePosA() { return motorA.p - homeAOffset; }
float getRelativePosB() { return motorB.p - homeBOffset; }
void canSendFrame(uint32_t id, const uint8_t* data, uint8_t dlc) {
  assert(dlc == 8); replyId = id; memcpy(reply, data, 8); ++replies;
}
void sendCompactCurrent(char) {}
float getAxisPhaseCurrent(char, uint8_t p) { return .1f * (p+1); }
void saveZeroOffsetsToFlash() { ++saved; }
void resetMitAxis(char);
void sleepAxis(char a) { (a == 'A' ? sleepA : sleepB) = true; resetMitAxis(a); }
void sleepAllAxis() { sleepAxis('A'); sleepAxis('B'); }
bool wakeAxis(char a) {
  if (systemProtected || (a == 'A' ? motorA : motorB).motor_status != FOCMotorStatus::motor_ready) return false;
  (a == 'A' ? sleepA : sleepB) = false; resetMitAxis(a); return true;
}
void setCurrentPositionAsZero(char a, bool) {
  (a == 'A' ? homeAOffset : homeBOffset) = (a == 'A' ? motorA : motorB).p;
}
void clearFaultLatch() { systemProtected = false; }
BLDCMotor* getAxisMotor(char a) { return a=='A'?&motorA:a=='B'?&motorB:nullptr; }
PIDController* getAxisPid(BLDCMotor& m,char l){return l=='P'?&m.PID_angle:&m.PID_velocity;}
bool saveCanPidValues(){return true;}

'''

CHECKS = r'''
int main() {
  runAxisControl(motorA, false, AXIS_MODE_POSITION, 0, 12.56637f, 0);
  assert(fabsf(motorA.target - 12.56637f) < .00001f);
  runAxisControl(motorA, true, AXIS_MODE_POSITION, 0, -7.0f, 0);
  assert(sensorA.updates == 1 && motorA.target > 12.0f);
  uint8_t param[8] = {4, 0, 0x55, 10, 1, 0, 0, 0};
  assert(handleMitFrame(0x7ff, param, 8));
  assert(replyId == 0x14 && reply[2] == 0x55 && reply[3] == 10 && reply[4] == 1);
  assert(sleepA); // Mode selection must not enable the motor.
  sleepA = false; // Upper2.0's boot hold is awake, but CAN still requires FC.
  uint8_t early[8] = {0x8c,0xa2,0x7c,0xc0,0x41,0x66,0x68,0x01};
  handleMitFrame(4, early, 8);
  assert(modeA == 1 && !mitEnabled[0]);
  sleepA = true;
  param[4] = 9; handleMitFrame(0x7ff, param, 8);
  assert(reply[4] == 1); // Unsupported modes must not be acknowledged as selected.
  uint8_t control[8] = {0x8c,0xa2,0x7c,0xc0,0x41,0x66,0x68,0x01};
  handleMitFrame(4, control, 8); assert(modeA == 1); // Disabled command ignored.
  uint8_t special[8] = {255,255,255,255,255,255,255,0xfc};
  handleMitFrame(4, special, 8);
  assert(!sleepA && modeA == AXIS_MODE_MIT && replyId == 0x14 && reply[0] == 0x14);
  assert(mitCommands[0].kp == 0 && mitCommands[0].torque == 0);
  handleMitFrame(4, control, 8); runMitControl(motorA);
  assert(motorA.target == Ifoc); // Large request saturates to physical current limit.
  special[7] = 0xfd; handleMitFrame(4, special, 8);
  assert(sleepA && reply[0] == 4 && mitCommands[0].kp == 0);
  handleMitFrame(4, control, 8); assert(mitCommands[0].kp == 0);
  special[7] = 0xfc; handleMitFrame(4, special, 8);
  assert(mitCommands[0].kp == 0 && mitCommands[0].torque == 0);
  motorB.motor_status = FOCMotorStatus::motor_init_failed;
  handleMitFrame(5, special, 8); assert(sleepB && replyId == 0x15 && reply[0] == 5);
  param[2] = 0x33; param[3] = 21; handleMitFrame(0x7ff, param, 8);
  float pmax; memcpy(&pmax, reply + 4, 4); assert(pmax == 12.5f);
  param[3]=0x65; handleMitFrame(0x7ff,param,8);
  float val; memcpy(&val,reply+4,4); assert(val==Ifoc);
  int beforeUnsupported = replies; param[3]=3; handleMitFrame(0x7ff,param,8);
  assert(replies == beforeUnsupported);
  param[3]=6; handleMitFrame(0x7ff,param,8);
  memcpy(&val,reply+4,4); assert(val==A_MAX_VEL);

  param[3]=0x63; handleMitFrame(0x7ff,param,8);
  memcpy(&val,reply+4,4); assert(val==aMaxPos);
  param[2]=0x55; param[3]=6; float speed=2.0f; memcpy(param+4,&speed,4);
  handleMitFrame(0x7ff,param,8);
  assert(aMaxVel==2.0f && bMaxVel==B_MAX_VEL && sleepA);
  speed=NAN; memcpy(param+4,&speed,4); handleMitFrame(0x7ff,param,8);
  memcpy(&speed,reply+4,4); assert(speed==2.0f && aMaxVel==2.0f);
  aMaxVel=A_MAX_VEL; param[2]=0x33; sleepA=false; memset(param+4,0,4);
  param[2]=0x55; param[3]=0x65;
  float newIf=.3f; memcpy(param+4,&newIf,4); handleMitFrame(0x7ff,param,8);
  assert(IfocA==.3f && motorA.current_limit==.3f && IfocB==.5f && motorB.current_limit==.5f);
  newIf=INFINITY; memcpy(param+4,&newIf,4); handleMitFrame(0x7ff,param,8);
  memcpy(&newIf,reply+4,4); assert(newIf==.3f && IfocA==.3f);
  IfocA=IfocB=Ifoc=.5f; applyIfoc(); param[2]=0x33; memset(param+4,0,4);
  param[2]=0x55; param[3]=0x63; float bound=20;
  memcpy(param+4,&bound,4); handleMitFrame(0x7ff,param,8);
  assert(aMaxPos==20 && aMinPos==-20 && sleepA);
  bound=-1; memcpy(param+4,&bound,4); handleMitFrame(0x7ff,param,8);
  assert(aMaxPos==20 && aMinPos==-20);
  bound=INFINITY; memcpy(param+4,&bound,4); handleMitFrame(0x7ff,param,8);
  assert(isinf(aMaxPos) && aMinPos<0);
  param[0]=5; bound=30; memcpy(param+4,&bound,4); handleMitFrame(0x7ff,param,8);
  assert(bMaxPos==30 && bMinPos==-30 && sleepB);
  bound=INFINITY; memcpy(param+4,&bound,4); handleMitFrame(0x7ff,param,8);
  assert(isinf(bMaxPos) && bMinPos<0); param[0]=4;
  aMaxPos=A_MAX_POS; aMinPos=A_MIN_POS; sleepA=false;
  param[2]=0x33; memset(param+4,0,4);
  // Per-axis wire ranges: writes disable, invalid values echo unchanged.
  for (unsigned r=0;r<3;++r) {
    param[0]=4; param[2]=0x55; param[3]=21+r;
    float range=float(r+1); memcpy(param+4,&range,4);
    handleMitFrame(0x7ff,param,8);
    assert(mitRanges[0][r]==range && sleepA && !mitEnabled[0]);
    range=NAN; memcpy(param+4,&range,4); handleMitFrame(0x7ff,param,8);
    memcpy(&range,reply+4,4); assert(range==float(r+1));
  }
  assert(mitRanges[1][0]==12.5f && mitRanges[1][1]==30 && mitRanges[1][2]==10);
  uint8_t full[8]={255,255,255,255,255,255,255,255};
  auto decoded=UpperMit::unpack(full,1,2,3);
  assert(decoded.p==1 && decoded.v==2 && decoded.torque==3);
  uint8_t encoded[8]; UpperMit::feedback(encoded,4,true,1,2,3,1,2,3);
  assert(encoded[1]==255 && encoded[2]==255 && encoded[3]==255 && encoded[4]==255 && encoded[5]==255);
  mitRanges[0][0]=12.5f; mitRanges[0][1]=30; mitRanges[0][2]=10;
  param[2]=0x33;
  sleepA=false; memset(param+4,0,4);
  int count = replies; param[3] = 0x7f; handleMitFrame(0x7ff, param, 8);
  assert(replies == count); // Unsupported register has no fabricated reply.
  assert(!handleMitFrame(1, control, 8));
  handleMitFrame(4, control, 7); assert(replies == count);
  motorA.p = 7.0f;
  param[2] = 0xcc; handleMitFrame(0x7ff, param, 8);
  float reported = UpperMit::decode((uint32_t(reply[1]) << 8) | reply[2], -12.5f, 12.5f, 16);
  assert(fabsf(reported - 7.0f) < .001f); // Feedback must not fold at pi/2pi.
  motorA.p = -7.0f; handleMitFrame(0x7ff, param, 8);
  reported = UpperMit::decode((uint32_t(reply[1]) << 8) | reply[2], -12.5f, 12.5f, 16);
  assert(fabsf(reported + 7.0f) < .001f);
  motorA.p = 1.2f; special[7] = 0xfe; handleMitFrame(4, special, 8);
  assert(homeAOffset == 0); // Awake FE is rejected for the addressed axis.
  special[7] = 0xfd; handleMitFrame(4, special, 8);
  special[7] = 0xfe; handleMitFrame(4, special, 8);
  assert(homeAOffset == motorA.p && mitCommands[0].kp == 0);
  homeAOffset = homeBOffset = 0;
  motorA.p = aMaxPos;
  runAxisControl(motorA, false, AXIS_MODE_VELOCITY, 1, 0, 0);
  assert(motorA.controller == MotionControlType::angle && motorA.target == aMaxPos);
  runAxisControl(motorA, false, AXIS_MODE_VELOCITY, -1, 0, 0);
  assert(motorA.controller == MotionControlType::velocity && motorA.target == -1);
  special[7] = 0xfc; handleMitFrame(4, special, 8);
  setAxisMitCommand('A', 100, 0, 1, 0, .1f);
  assert(mitCommands[0].p == aMaxPos);
  runAxisControl(motorA, false, AXIS_MODE_MIT, 0, 0, 0);
  assert(motorA.controller == MotionControlType::angle && motorA.target == aMaxPos);
  setAxisMitCommand('A', 0, 0, 1, 0, 0);
  runAxisControl(motorA, false, AXIS_MODE_MIT, 0, 0, 0);
  assert(motorA.controller == MotionControlType::torque && motorA.target < 0);
  motorB.p = -20.0f;
  runAxisControl(motorB, false, AXIS_MODE_TORQUE, 0, 0, -.1f);
  assert(motorB.controller == MotionControlType::torque && motorB.target == -.1f);
  // FE saves immediately while its peer runs, without sleeping that peer.
  sleepAxis('A'); sleepB = false;
  int beforeSave = saved;
  motorA.p = .4f; special[7] = 0xfe; handleMitFrame(4, special, 8);
  assert(homeAOffset == .4f && saved == beforeSave + 1 && !damiaoSavePending);
    assert(!sleepB);
  sleepAxis('B'); serviceDamiaoPersistence();
  assert(saved == beforeSave + 1 && !damiaoSavePending);
  homeAOffset = 0; motorA.p = 0;
  for (int selected = 2; selected <= 4; ++selected) {
    param[2] = 0x55; param[3] = 10; param[4] = selected;
    handleMitFrame(0x7ff, param, 8);
    assert(reply[4] == selected && sleepA);
    special[7] = 0xfc; handleMitFrame(4, special, 8);
    uint8_t payload[8] = {};
    float p = .1f, v = .2f;
    memcpy(payload, &p, 4); memcpy(payload + 4, &v, 4);
    if (selected == 4) { payload[4]=20; payload[5]=0; payload[6]=0xe8; payload[7]=3; }
    handleMitFrame((selected - 1) * 0x100 + 4, payload, 8);
    assert(modeA == (selected == 3 ? AXIS_MODE_VELOCITY : AXIS_MODE_POSITION));
    assert(fabsf(motorA.target - .1f) < .0001f);
    if (selected == 4) assert(fabsf(motorA.current_limit - Ifoc * .1f) < .0001f);
    stopCanMitAxes(); assert(sleepA && !mitEnabled[0]);
  }
  special[7]=0xfc; handleMitFrame(4,special,8);
  stopCanMitAxes();
  assert(sleepA && !mitEnabled[0] && motorA.current_sp == 0);
  motorA.motor_status=FOCMotorStatus::motor_ready;
  special[7]=0xfc; handleMitFrame(4,special,8);
  special[7]=0xf9; handleMitFrame(4,special,8);
  assert(modeA==AXIS_MODE_POSITION && targetPosA==0 && motorA.target==getAbsoluteTargetA(0));
  sleepAxis('A'); targetPosA=1;
  handleMitFrame(4,special,8); assert(targetPosA==1 && sleepA);
  // Upper damping is a distinct state, resists either velocity sign and ignores setpoints.
  motorA.motor_status = FOCMotorStatus::motor_ready; systemProtected=false;
  special[7]=0xf8; handleMitFrame(4,special,8);
  assert(!sleepA && dampingActive[0] && reply[0]==0x24);
  motorA.v=1; assert(getMitDemand(motorA)<0);
  motorA.v=-1; assert(getMitDemand(motorA)>0);
  motorA.v=0; assert(getMitDemand(motorA)==0);
  handleMitFrame(4,control,8); assert(dampingActive[0] && mitCommands[0].kp==0);
  special[7]=0xfc;handleMitFrame(4,special,8);assert(reply[0]==0x14 && !dampingActive[0]);
  special[7]=0xfd;handleMitFrame(4,special,8);assert(reply[0]==4 && sleepA);
  motorB.motor_status=FOCMotorStatus::motor_init_failed;
  special[7]=0xf8;handleMitFrame(5,special,8);assert(sleepB && reply[0]==5 && !dampingActive[1]);
  float gain=2.5f;param[0]=4;param[2]=0x55;param[3]=0x70;memcpy(param+4,&gain,4);
  handleMitFrame(0x7ff,param,8);assert(getAxisPidGain('A',0x70)==gain && getAxisPidGain('B',0x70)==0);
  assert(sleepA && reply[3]==0x70);param[2]=0x33;handleMitFrame(0x7ff,param,8);
  float actual;memcpy(&actual,reply+4,4);assert(actual==gain);
  assert(!setAxisPidGain('A',0x70,NAN) && !setAxisPidGain('A',0x70,-1));
  for(uint8_t r=0x70;r<=0x75;++r){assert(setAxisPidGain('B',r,float(r)));assert(getAxisPidGain('B',r)==r);}
  special[7]=0xf8;handleMitFrame(4,special,8);stopCanMitAxes();assert(sleepA && !dampingActive[0]);
  // The production control loop must stop both axes on invalid ADC feedback.
  sleepA = sleepB = false;
  currentSenseB.good = false;
  runAxisControl(motorB, false, AXIS_MODE_TORQUE, 0, 0, .1f);
  assert(sleepA && sleepB);
  // RAM tracing never samples A, stops at capacity, and keeps cached current
  // alongside the next commanded current without modifying the measurement.
  mitTraceCount=0;mitTraceArmed=true;
  runMitControl(motorA);assert(mitTraceCount==0);
  motorB.current.q=.012f;motorB.v=.3f;motorB.shaft_velocity=.2f;
  for(unsigned i=0;i<300;++i) runMitControl(motorB);
  assert(mitTraceCount==256 && !mitTraceArmed);
  uint8_t group[8]={0,0,0x66,0x2e,0x66,0x32,0,0};
  assert(handleMitFrame(0x704,group,8));
  assert(fabs(getAxisPidGain('A',0x73)-.0999755859375f)<1e-7f);
  assert(fabs(getAxisPidGain('A',0x74)-.199951171875f)<1e-7f);
  assert(getAxisPidGain('A',0x75)==0 && sleepA);
  uint8_t positionGroup[8]={0,0,0x80,0x4f,0,0x44,0,0x40};
  assert(handleMitFrame(0x725,positionGroup,8));
  assert(getAxisPidGain('B',0x70)==30 && getAxisPidGain('B',0x71)==4 && getAxisPidGain('B',0x72)==2);
  positionGroup[6]=0;positionGroup[7]=0x7e; // NaN: reject whole group
  positionGroup[2]=0;positionGroup[3]=0x3c;
  handleMitFrame(0x725,positionGroup,8);assert(getAxisPidGain('B',0x70)==30);
  group[0]=1;handleMitFrame(0x704,group,8);assert(getAxisPidGain('A',0x75)==0);
  assert(!handleMitFrame(0x703,group,8));
  assert(UpperMit::halfLe((const uint8_t*)"\1\0")==ldexpf(1,-24));
  for(unsigned i=0;i<256;++i) {
    assert(mitTrace[i].measuredIq==.012f && mitTrace[i].nextIq==0);
    assert(mitTrace[i].rawV==.3f && mitTrace[i].pidV==.2f);
    if(i)assert(uint32_t(mitTrace[i].us-mitTrace[i-1].us)>=1000);
  }
}
'''


class MitHandlerTest(unittest.TestCase):
    def compile_run(self, source):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory)
            (path / "test.cpp").write_text(source, encoding="utf-8")
            subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT), str(path / "test.cpp"),
                            "-o", str(path / "test.exe")], check=True, capture_output=True)
            result = subprocess.run([str(path / "test.exe")], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_real_handler_state_transitions(self):
        handler = (ROOT / "Mit.ino").read_text(encoding="utf-8").replace('#include "Globals.h"', '')
        config = '\n'.join(line for line in (ROOT / "Config.h").read_text(encoding="utf-8").splitlines()
                           if not line.startswith(('#include', '#pragma')))
        motor = (ROOT / "Motor.ino").read_text(encoding="utf-8")
        run_control = motor[motor.index('void runAxisControl('):motor.index('void setAxisTorqueCurrent(')]
        self.compile_run(FIXTURE.replace('#include "Config.h"', config) + motor[motor.index('float getAxisPidGain('):motor.index('bool saveCanPidValues()')] + handler + run_control + CHECKS)

    def test_can_disabled_branch_compiles(self):
        can = (ROOT / "Can.ino").read_text(encoding="utf-8")
        can = can.replace('#include "Globals.h"', '').replace('#include "CanTransport.h"', '')
        self.compile_run('#include <stdint.h>\n#include <string>\nusing String = std::string;\n#define ENABLE_CAN 0\n' + can + '\nint main() { setupCAN(); handleCAN(); canSendFrame(4, nullptr, 0); }\n')


if __name__ == "__main__":
    unittest.main()

