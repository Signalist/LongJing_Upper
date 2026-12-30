#pragma once
#include "GatewayRouter.h"

// Handle complete commands only on the motor loop. Each stream has separate
// storage; a partial line cannot be continued by another connection.
struct GatewayStream {
  UpperGateway::Stream input;
  void dispatch(uint8_t source, UpperGateway::Stream::Event e) {
    using S=UpperGateway::Stream;
    if (e==S::None) return;
#if ENABLE_CAN
    if (e==S::Group) {gatewayTx(source,input.text,input.age);return;}
    if (e==S::InvalidLine) {gatewayMalformed(source);return;}
#else
    if (e!=S::Legacy) {sendReply(source,"ERR, INVALID_OR_CAN_OFF");return;}
#endif
    handleCommand(String(input.text),source);
  }
  template<class Device> void service(Device& device,uint8_t source) {
    auto e=input.poll(millis());
    if (e!=UpperGateway::Stream::None) {dispatch(source,e);return;}
    int available=device.available();
    for(int n=0;n<128 && n<available;n++) {
      int c=device.read();
      if(c<0) break;
      e=input.feed(char(c),millis());
      if(e!=UpperGateway::Stream::None) {dispatch(source,e);return;}
    }
  }
};
