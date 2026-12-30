#pragma once
#include "GatewayRouter.h"

// Called only on the main motor loop. BLE callbacks may only enqueue commands.
struct GatewayPort {
  uint32_t now() {return millis();}
  uint8_t source=UpperGateway::USB;
  uint32_t epoch() {return gatewayEpoch(source);}
  bool connected() {return canInstalled && gatewayConnected(source);}
  bool button() {
#if UPPER4_ENABLE_PIN >= 0
    return digitalRead(UPPER4_ENABLE_PIN)==LOW;
#else
    return false;
#endif
  }
  bool asleep() {return sleepA && sleepB;}
  bool permit() {
    return connected() && button() && !systemProtected && !hasAnyFaultLatch() &&
      !hasAnyCurrentFault() && digitalRead(PIN_A_FAULT) && digitalRead(PIN_B_FAULT) &&
      currentSenseA.healthy() && currentSenseB.healthy() &&
      IfocA==FOC_CURRENT_LIMIT_DEFAULT && IfocB==FOC_CURRENT_LIMIT_DEFAULT &&
      motorA.motor_status==FOCMotorStatus::motor_ready && motorB.motor_status==FOCMotorStatus::motor_ready;
  }
  bool inBounds(unsigned i,float p) {
    return i<3 || (i==3 ? p>aMinPos+.01f && p<aMaxPos-.01f : p>bMinPos+.01f && p<bMaxPos-.01f);
  }
  void wrist(unsigned id,const uint8_t* d) {handleMitFrame(id,d,8);}
  bool send(unsigned id,const uint8_t* d) {
    twai_message_t f={};
    f.identifier=id; f.data_length_code=8; memcpy(f.data,d,8);
    return twai_transmit(&f,0)==ESP_OK;
  }
  void stop() {
    sleepAllAxis();
    twai_clear_transmit_queue();
    const uint8_t fd[]={255,255,255,255,255,255,255,253};
    for(unsigned n=1;n<=3;n++) send(n,fd);
  }
  bool txFailed=false;
  void notify(const char* msg) {txFailed=!gatewayWrite(source,msg);}
  void reject(uint8_t channel,const char* why) {
    char out[64]; snprintf(out,sizeof out,"ERR, %s",why);
    gatewayWrite(channel,out);
  }
  void error(const char* why) {reject(source,why);}
};
static GatewayPort gatewayPort;
static UpperGateway::Router<GatewayPort> gateway(gatewayPort);
void gatewayMalformed(uint8_t source) {gateway.malformed(source);}
bool gatewayBusy() {return gateway.reserved();}
bool gatewayReject(uint8_t source) {
  if (gatewayBusy() || (gateway.nativeMask && source!=UpperGateway::Lower)) {
    gatewayPort.reject(source,"BUSY");return true;
  }
  return false;
}
void gatewayError(uint8_t source,const char* reason) {gatewayPort.reject(source,reason);}
void gatewayTx(uint8_t source,const char* cmd,uint32_t age) {
  if (!canInstalled) {gatewayError(source,"CAN_OFF");return;}
  gateway.submitFrom(source,cmd,age);
}
