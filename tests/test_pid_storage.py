import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class PidStorageTest(unittest.TestCase):
 def test_can_gains_roundtrip_existing_nvs_keys(self):
  source=(ROOT/'Motor.ino').read_text(encoding='utf8')
  functions=source[source.index('static BLDCMotor* getAxisMotor('):source.index('static String getSinglePidInfo(')]
  fixture=r'''
#include <cmath>
#include <cassert>
#include <cstdint>
#include <map>
#include <string>
using std::isfinite;
struct PIDController{float P=0,I=0,D=0;void reset(){}};
struct BLDCMotor{PIDController PID_angle,PID_velocity;}motorA,motorB;
bool pidPrefsReady=false;int sleepsA=0,sleepsB=0;
void sleepAxis(char a){(a=='A'?sleepsA:sleepsB)++;}
struct{void println(const char*){}}Serial;
struct Store{
 std::map<std::string,float> data; bool writable=true,available=true;
 bool begin(const char* ns,bool){assert(std::string(ns)=="zh_pid_ssi");return available;}
 float getFloat(const char*k,float fallback){return data.count(k)?data[k]:fallback;}
 unsigned putFloat(const char*k,float v){if(!writable)return 0;data[k]=v;return sizeof(float);}
}pidPrefs;
'''
  checks=r'''
int main(){
 for(uint8_t r=0x70;r<=0x75;r++){assert(setAxisPidGain('A',r,r-0x6f));assert(setAxisPidGain('B',r,r-0x65));}
 assert(pidPrefs.data.empty()); // CAN writes are RAM-only until AA save.
 assert(saveCanPidValues());assert(pidPrefs.data.size()==12);
 assert(pidPrefs.data["PAP"]==1 && pidPrefs.data["PBD"]==13);
 assert(pidPrefs.data["VAP"]==4 && pidPrefs.data["VBD"]==16);
 motorA={};motorB={};pidPrefsReady=false;loadPidValuesFromFlash();
 for(uint8_t r=0x70;r<=0x75;r++){assert(getAxisPidGain('A',r)==r-0x6f);assert(getAxisPidGain('B',r)==r-0x65);}
 int prior=sleepsA;setAxisPidGain('A',0x70,1);assert(sleepsA==prior);
 assert(!setAxisPidGain('A',0x70,INFINITY));assert(!setAxisPidGain('A',0x70,-1));
 pidPrefs.writable=false;assert(!saveCanPidValues());
 pidPrefsReady=false;pidPrefs.available=false;assert(!saveCanPidValues());
}
'''
  with tempfile.TemporaryDirectory() as d:
   p=pathlib.Path(d);(p/'test.cpp').write_text(fixture+functions+checks)
   subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror',str(p/'test.cpp'),'-o',str(p/'test.exe')],check=True,capture_output=True)
   subprocess.run([str(p/'test.exe')],check=True)
