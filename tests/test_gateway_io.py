"""Run firmware dispatch/return code with simulated USB, BLE, TCP and TWAI ports."""
from pathlib import Path
import subprocess
import tempfile
import unittest
import sys
import socket

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from gateway_read import REQUEST, snapshot

STUBS = r'''
#include <cassert>
#include <cstdio>
#include <deque>
#include <string>
#include <cstring>
#include <cstdint>
#include "CanTransport.h"
#define ENABLE_CAN 1
#define ENABLE_BLE 1
#define WIFI_MODE 3
#define UPPER_WIFI_AP 3
#define WIFI_MODE_OFF 0
#define UPPER4_ENABLE_PIN -1
#define WIFI_AP_SSID "test"
#define WIFI_TCP_PORT 5090
#define MSG_DONTWAIT 1
#define MSG_PEEK 2
#define COMMAND_MAX_LENGTH 192
#define CAN_COMMAND_ID 0x590
#define CAN_REPLY_ID 0x591
#define CAN_TX_TIMEOUT_MS 500
#define CAN_FRAGMENT_TIMEOUT_MS 100
using String=std::string;
static uint32_t clockMs=100;
uint32_t millis(){return clockMs;}
struct Endpoint {
  bool open=true;
  std::string in,out;
  operator bool() const {return open;}
  bool connected(){return open;}
  void stop(){open=false;}
  void setNoDelay(bool){}
  int fd(){return 3;}
  int available(){return in.size();}
  int availableForWrite(){return 512;}
  int read(){char c=in.front();in.erase(0,1);return c;}
  size_t write(const uint8_t* d,size_t n){out.append((const char*)d,n);return n;}
  void printf(const char*,...){}
} Serial,wifiClient;
using WiFiClient=Endpoint;
struct { Endpoint accept(){Endpoint x;x.open=false;return x;} } wifiServer;
int send(int fd,const char* data,int n,int){assert(fd==3);wifiClient.out.append(data,n);return n;}
int recv(int,void*,int,int){return -1;}
bool tcpOnline=true,usbOnline=true,bleDeviceConnected=true;
uint32_t bleEpoch=1,tcpEpoch=1,usbEpoch=1;
char apKey[]="test";
String ble,legacy;
int legacySource=-1;
void bleSendText(const String& s){ble=s;}
struct BlePending {uint32_t epoch,received;char text[193];} incoming;
bool bleCommands=true;
constexpr int pdTRUE=1;
int xQueueReceive(bool,BlePending* p,int){*p=incoming;return pdTRUE;}
void handleCommand(String s,uint8_t n){legacy=s;legacySource=n;}
uint32_t gatewayEpoch(uint8_t);
bool gatewayConnected(uint8_t);
bool gatewayWrite(uint8_t,const char*);
void gatewayMalformed(uint8_t);
void gatewayTx(uint8_t,const char*,uint32_t);
#include "GatewayStreams.h"
GatewayStream usbInput,tcpInput;
struct twai_message_t {
  unsigned identifier=0;
  uint8_t data_length_code=0,data[8]{};
  bool extd=false,rtr=false;
};
std::deque<twai_message_t> incomingCan,outgoing;
int twai_transmit(const twai_message_t* f,int){outgoing.push_back(*f);return 0;}
int twai_receive(twai_message_t* f,int){if(incomingCan.empty())return -1;*f=incomingCan.front();incomingCan.pop_front();return 0;}
constexpr int ESP_OK=0,TWAI_ALERT_RX_QUEUE_FULL=1,TWAI_STATE_RUNNING=0,TWAI_STATE_BUS_OFF=1,TWAI_STATE_RECOVERING=2,TWAI_STATE_STOPPED=3;
struct twai_status_info_t {int state;};
void twai_read_alerts(uint32_t*,int){}
int twai_get_status_info(twai_status_info_t*){return 0;}
void twai_clear_transmit_queue(){outgoing.clear();}
void twai_clear_receive_queue(){incomingCan.clear();}
void twai_initiate_recovery(){}
void twai_start(){}
void stopCanMitAxes(){}
void serviceDamiaoPersistence(){}
bool sleepA=true,sleepB=true,systemProtected=false;
void sleepAllAxis(){sleepA=sleepB=true;}
bool hasAnyFaultLatch(){return false;}
bool hasAnyCurrentFault(){return false;}
int PIN_A_FAULT=1,PIN_B_FAULT=2;
int digitalRead(int){return 1;}
struct Sense{bool healthy(){return true;}} currentSenseA,currentSenseB;
float IfocA=.5f,IfocB=.5f,FOC_CURRENT_LIMIT_DEFAULT=.5f;
float aMinPos=-7,aMaxPos=7,bMinPos=-7,bMaxPos=7;
enum class FOCMotorStatus{motor_ready};
struct Motor{FOCMotorStatus motor_status;} motorA,motorB;
bool handleMitFrame(uint32_t,const uint8_t*,uint8_t);
'''

CHECKS = r'''
bool handleMitFrame(uint32_t id,const uint8_t* d,uint8_t len) {
  if(id!=0x7ff || len!=8 || d[0]<4 || d[0]>5) return false;
  uint8_t data[8]={d[0],0x80,0,0x7f,0xf7,0xff,0,0};
  canSendFrame(16+d[0],data,8);return true;
}
static void raw(unsigned id,int n) {
  twai_message_t f;
  f.identifier=id;f.data_length_code=8;f.data[0]=n;f.data[2]=0xcc;
  incomingCan.push_back(f);
}
static void lower(const String& s) {
  for(unsigned pos=0;pos<s.size();pos+=6) {
    twai_message_t f; f.identifier=0x590;
    unsigned n=std::min<size_t>(6,s.size()-pos);
    f.data[0]=(pos==0?128:0)|(pos+n==s.size()?64:0)|(pos/6);f.data[1]=7;
    f.data_length_code=2+n;memcpy(f.data+2,s.data()+pos,n);incomingCan.push_back(f);
  }
  while(!incomingCan.empty()) handleCAN();
}
static void finishRemote() {
  assert(outgoing.size()==3);
  for(unsigned n=1;n<=3;n++) {
    auto f=outgoing.front();outgoing.pop_front();
    assert(f.identifier==0x7ff && f.data[0]==n && f.data[2]==0xcc);
    f.identifier=16+n;f.data[1]=0x80;f.data[2]=0;f.data[3]=0x7f;f.data[4]=0xf7;f.data[5]=0xff;
    incomingCan.push_front(f);
  }
  handleCAN();
}
int main() {
  canInstalled=true;
  String request,answer;
  for(char n='1';n<='5';n++) {
    if(!request.empty()){request+='\n';answer+='\n';}
    request+=String("TX,7FF,0")+n+"00CC0000000000";
    answer+=String("RX,01")+n+",0"+n+"80007FF7FF0000";
  }
  for(int src=0;src<=3;src++) {
    clockMs+=10;
    Serial.out.clear();wifiClient.out.clear();ble.clear();
    if(src==0) {
      Serial.in=request.substr(0,27);handleSerialCommand();assert(outgoing.empty());
      Serial.in=request.substr(27)+"\r\n";handleSerialCommand();
    } else if(src==1) {
      incoming.epoch=bleEpoch;incoming.received=millis();strcpy(incoming.text,request.c_str());
      handleBLECommand();
    } else if(src==2) {
      wifiClient.in=request.substr(0,31);handleWiFiCommand();assert(outgoing.empty());
      ++clockMs;wifiClient.in=request.substr(31)+"\n";handleWiFiCommand();
    } else lower(request);
    finishRemote();
    assert(Serial.out==(src==0?answer+"\r\n":""));
    assert(ble==(src==1?answer:""));
    assert(wifiClient.out==(src==2?answer+"\r\n":""));
    if(src==3) {
      while(canTxCount) pumpCanTx();
      CanTextReceiver<192> rx;
      for(auto f:outgoing) {
        assert(f.identifier==0x591);
        assert(rx.feed(f.data,f.data_length_code,millis())>=0);
      }
      assert(!rx.active && rx.text==answer);outgoing.clear();
    }
    assert(outgoing.empty());
  }
  for(int n=1;n<=5;n++) raw(0x7ff,n);
  handleCAN();handleCAN();
  assert(outgoing.size()==2 && outgoing.front().identifier==0x14 && outgoing.back().identifier==0x15);
  outgoing.clear();
  lower("STAT?");assert(legacySource==3 && legacy=="STAT?");
  Serial.in="STATA?\r\n";handleSerialCommand();assert(legacySource==0 && legacy=="STATA?");
  ++clockMs;wifiClient.in="STATB?\n";handleWiFiCommand();assert(legacySource==2 && legacy=="STATB?");
  strcpy(incoming.text,"FAULT?");handleBLECommand();assert(legacySource==1 && legacy=="FAULT?");
  ++clockMs;wifiClient.in=request+"\n";handleWiFiCommand();assert(gateway.waiting);
  wifiClient.open=false;++clockMs;handleWiFiCommand();handleCAN();assert(!gateway.reserved());
  assert(!tcpOnline && tcpEpoch==2);
}
'''

class GatewayIO(unittest.TestCase):
    def test_read_only_client_socket_fragments(self):
        client,server=socket.socketpair()
        with client,server:
            client.settimeout(1)
            server.settimeout(1)
            expected=[f"RX,01{n},0{n}80007FF7FF0000" for n in range(1,6)]
            server.sendall(("Connected to Upper3.0-FOC\r\n"+"\r\n".join(expected)+"\r\n").encode())
            self.assertEqual(snapshot(client.sendall,lambda:client.recv(7)),expected)
            request=bytearray()
            while len(request)<len(REQUEST):
                request.extend(server.recv(512))
            self.assertEqual(request,REQUEST)
            self.assertEqual(len(request),120)
            for n,line in enumerate(request.splitlines(),1):
                self.assertEqual(line,f"TX,7FF,0{n}00CC0000000000".encode())

    def test_read_only_client_rejects_errors(self):
        with self.assertRaises(RuntimeError):
            snapshot(lambda x:len(x),lambda:b"ERR, BUSY\r\n")
        with self.assertRaises(ValueError):
            snapshot(lambda x:len(x),lambda:b"RX,011,0280007FF7FF0000\n")

    def test_firmware_port_dispatch_and_response(self):
        can = (ROOT / "Can.ino").read_text(encoding="utf-8")
        comm = (ROOT / "Commu.ino").read_text(encoding="utf-8")
        code = (STUBS + can[can.index("static bool canInstalled"):can.index("void setupCAN()")]
                + can[can.index("static void pumpCanTx()"):can.index("void flushCanTx")]
                + can[can.index("void handleCAN()"):can.index("#else\nvoid canSendFrame")]
                + comm[comm.index("#if ENABLE_CAN\nuint32_t gatewayEpoch"):] + CHECKS)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "test.cpp"
            path.write_text(code,encoding="utf-8")
            exe = path.with_suffix(".exe")
            subprocess.run(["g++","-std=c++17","-Wall","-Wextra","-Werror","-I",str(ROOT),
                            str(path),"-o",str(exe)],check=True)
            subprocess.run([str(exe)],check=True,timeout=10)

if __name__ == "__main__":
    unittest.main()
