import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class AlignmentGuardTest(unittest.TestCase):
 def test_failed_pp_invalidates_calibration(self):
  source=(ROOT/'Motor.ino').read_text(encoding='utf8')
  start=source.index('    if (checkPolePairs && !motor.pp_check_result)')
  end=source.index('    if (!sense.healthy())',start)
  guard=source[start:end]
  code=r'''
#include <cassert>
enum class Direction { UNKNOWN, CW };
enum class FOCMotorStatus { motor_ready, motor_calib_failed };
constexpr float NOT_SET=-12345;
struct Motor {bool pp_check_result; FOCMotorStatus motor_status; Direction sensor_direction; float zero_electric_angle;};
struct Log {void print(char){} void println(const char*){}} Serial;
void verify(Motor& motor,bool checkPolePairs,int& focOk){char axis='B';
'''+guard+r'''
}
int main(){
 Motor m{false,FOCMotorStatus::motor_ready,Direction::CW,6.0f};int ok=1;
 verify(m,true,ok);assert(!ok);assert(m.motor_status==FOCMotorStatus::motor_calib_failed);
 assert(m.sensor_direction==Direction::UNKNOWN && m.zero_electric_angle==NOT_SET);
 m={true,FOCMotorStatus::motor_ready,Direction::CW,.4f};ok=1;verify(m,true,ok);assert(ok && m.motor_status==FOCMotorStatus::motor_ready);
 m.pp_check_result=false;verify(m,false,ok);assert(ok && m.sensor_direction==Direction::CW);
}
'''
  with tempfile.TemporaryDirectory() as folder:
   p=pathlib.Path(folder);(p/'test.cpp').write_text(code)
   subprocess.run(['g++','-std=c++11',str(p/'test.cpp'),'-o',str(p/'test.exe')],check=True,capture_output=True)
   subprocess.run([str(p/'test.exe')],check=True)
