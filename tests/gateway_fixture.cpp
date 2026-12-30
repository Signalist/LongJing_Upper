// Hardware-free integration fixture. Input: <ms> <line count>, followed by actual TX lines.
#include "../GatewayRouter.h"
#include "../CanTransport.h"
#include <cstdlib>
#include <cassert>
#include <iostream>
#include <string>
static int channel=1; // 0 USB, 1 BLE, 2 TCP, 3 fragmented Lower, 4 native Lower
struct Sim {
  uint8_t source=1;
  bool native=false;
  int replySource=-1, rejected=-1;
  void reject(uint8_t n,const char* why) {rejected=n;assert(!strcmp(why,"BUSY") || !strcmp(why,"STALE"));}
  unsigned time=0, generation=1, stops=0, sends=0;
  bool down=false, link=true, power[5]={};
  float p[5]={-.9f,1.2449454f,2.2f,1.57f,-.92f};
  std::string result;
  UpperGateway::Frame queued[3]{};
  unsigned pending=0;
  uint32_t now(){return time;}
  bool connected(){return link;}
  uint32_t epoch(){return generation;}
  bool permit(){return down && link;}
  bool button(){return down;}
  bool asleep(){return !power[3] && !power[4];}
  bool inBounds(unsigned,float){return true;}
  void stop(){++stops;pending=0;for(auto& x:power)x=false;}
  bool send(unsigned id,const uint8_t* d){
    assert(pending<3); ++sends;
    auto& f=queued[pending++]; f.id=id;memcpy(f.data,d,8);return true;
  }
  void wrist(unsigned id,const uint8_t* d);
  void respond(unsigned id,const uint8_t* d,bool local);
  void notify(const char* s){result=s;replySource=source;}
  void error(const char* s){result=std::string("ERR, ")+s;}
} io;
UpperGateway::Router<Sim> g(io);
void Sim::wrist(unsigned id,const uint8_t* d){respond(id,d,true);}
void Sim::respond(unsigned id,const uint8_t* d,bool local){
  unsigned node=id==2047?d[0]:id, i=node-1;
  assert(node>=1 && node<=5 && (node>=4)==local);
  uint8_t out[8]={};
  if(id==2047 && d[2]==0x33){
    memcpy(out,d,8);
    float f=d[3]==21?12.5f:d[3]==22?30.f:10.f;
    if(d[3]<=10) out[4]=1;else memcpy(out+4,&f,4);
  } else {
    if(id!=2047){
      int op=UpperMit::special(d);
      if(op==0xfc) power[i]=true;
      else if(op==0xfd) power[i]=false;
      else {assert(power[i]); p[i]=UpperMit::unpack(d).p;}
    }
    UpperMit::feedback(out,node,power[i],p[i],0,0);
  }
  if(native) {
    if(!local) assert(!g.consume(16+node,out,8));
    char row[24];UpperGateway::line(row,node,out);
    if(!result.empty()) result+='\n';
    result+=row;
  } else if(local) assert(g.reply(16+node,out,8,true));
  else assert(g.consume(16+node,out,8));
}
static void submit(const std::string& s) {
  io.result.clear();
  g.submit(s.c_str(),0);
  // Deliberately deliver the remote frames in reverse order.
  while(io.pending) {
    auto f=io.queued[--io.pending]; io.respond(f.id,f.data,false);
  }
}

static std::string fragments(const std::string& value,bool input) {
  CanTextReceiver<192> recv;
  for(size_t i=0;i<value.size();i+=6) {
    uint8_t bytes[8]={};
    unsigned n=value.size()-i<6?value.size()-i:6;
    bool end=i+n==value.size();
    bytes[0]=(i?0:128)|(i/6)|(end?64:0); bytes[1]=43;
    memcpy(bytes+2,value.data()+i,n);
    if(input) assert(!g.consume(0x590,bytes,2+n));
    assert(recv.feed(bytes,n+2,io.now())==(end?1:0));
  }
  return recv.text;
}
static void routed(const std::string& packet) {
  io.result.clear();io.replySource=-1;
  if(channel==4) {
    // Direct traffic is already present on the motor bus, not a second transmit.
    io.native=true;
    UpperGateway::Batch b;assert(b.parse(packet.c_str()));
    unsigned sent=io.sends;
    for(unsigned i=0;i<5;i++) if(b.mask&(1u<<i)) {
      auto& f=b.tx[i];
      assert(!g.consume(f.id,f.data,8));
      io.respond(f.id,f.data,i>=3);
    }
    assert(io.sends==sent && !g.busy());
    if(b.kind==UpperGateway::Enable || b.kind==UpperGateway::Drive) {
      assert(g.nativeMask==31);
      g.submitFrom(0,"TX,7FF,0100CC0000000000",0);
      assert(io.rejected==0 && !g.busy());
    }
    if(b.kind==UpperGateway::Disable) assert(!g.nativeMask);
    return;
  }
  if(channel==0 || channel==2) {
    static UpperGateway::Stream input;
    std::string lines;
    for(char c:packet) {if(channel==2 && c=='\n') lines+='\r';lines+=c;}
    lines+=channel==2?"\r\n":"\n";
    unsigned groups=0;
    for(char c:lines) {
      auto e=input.feed(c,io.now());
      if(e==UpperGateway::Stream::None) continue;
      assert(e==UpperGateway::Stream::Group);
      assert(input.text==packet);groups++;
      g.submitFrom(channel,input.text,input.age);
    }
    assert(groups==1);
  } else {
    auto s=channel==3?fragments(packet,true):packet;
    g.submitFrom(channel,s.c_str(),0);
  }
  if(g.reserved()) {
    for(unsigned n=0;n<4;n++) if(n!=io.source) {
      io.rejected=-1;
      g.submitFrom(n,"TX,7FF,0100CC0000000000",0);
      assert(io.rejected==int(n) && io.source==channel && g.reserved());
    }
  }
  while(io.pending) {
    auto f=io.queued[--io.pending];io.respond(f.id,f.data,false);
  }
  assert(io.replySource==channel);
  if(channel==3) io.result=fragments(io.result,false);
}
static void streamChecks() {
  using S=UpperGateway::Stream;
  S a,b;
  auto sendLine=[](S& in,const std::string& line,uint32_t t) {
    S::Event event=S::None;
    for(char c:line) {
      auto e=in.feed(c,t);
      if(e!=S::None) {assert(event==S::None);event=e;}
    }
    return event;
  };
  assert(sendLine(a,"STATA?\r\n",0)==S::Legacy && !strcmp(a.text,"STATA?"));
  assert(sendLine(a,"TX,7FF,0100CC",1)==S::None);
  assert(sendLine(b,"TX,7FF,0200CC0000000000\n",2)==S::None);
  assert(sendLine(a,"0000000000\r\n",3)==S::None);
  assert(a.poll(10)==S::Group && !strcmp(a.text,"TX,7FF,0100CC0000000000"));
  assert(b.poll(10)==S::Group && !strcmp(b.text,"TX,7FF,0200CC0000000000"));
  assert(sendLine(a,"TX,001,FFFFFFFFFFFFFFFC\n",20)==S::None);
  assert(a.poll(45)==S::InvalidLine);
  assert(sendLine(b,"TX,001,FFFFFFFFFFFFFFFC\nTX,001,FFFFFFFFFFFFFFFC\n",50)==S::InvalidLine);
  assert(sendLine(a,std::string(196,'A')+"REBOOT\n",60)==S::InvalidLine);
  assert(sendLine(b,"TX,001,FFFFFFFF",70)==S::None);
  b.reset(); // disconnected before completing the frame
  assert(sendLine(b,"STATB?\n",80)==S::Legacy && !strcmp(b.text,"STATB?"));
}

int main(int argc,char** argv) {
  if(argc>1) channel=std::atoi(argv[1]);
  streamChecks();  UpperGateway::Batch b;
  assert(!b.parse("TX,001,FFFFFFFFFFFFFFFC"));
  assert(!b.parse("TX,001,FFFFFFFFFFFFFFFE"));
  assert(!b.parse("TX,7FF,0100550A01000000"));
  assert(!b.parse("TX,7FF,0100CC0000000000\nTX,7FF,0100CC0000000000"));
  assert(!b.parse("TX,7FF,0100CC0000000000\nBAD"));
  assert(!b.parse("TX,7FF,0100CC000000000G"));
  assert(b.parse("TX,7FF,0100CC0000000000"));
  submit("TX,7FF,0100CC0000000000\nTX,001,FFFFFFFFFFFFFFFC");
  assert(!io.sends && io.result=="ERR, INVALID_OR_BUSY");
  submit("TX,001,FFFFFFFFFFFFFFFC\nTX,002,FFFFFFFFFFFFFFFC\nTX,003,FFFFFFFFFFFFFFFC\nTX,004,FFFFFFFFFFFFFFFC\nTX,005,FFFFFFFFFFFFFFFC");
  assert(!io.sends && io.result=="ERR, INTERLOCK");
  assert(b.parse("TX,7FF,0400330A00000000"));
  submit("TX,7FF,0400330A00000000");
  assert(io.result=="RX,014,0400330A01000000" && !io.sends);
  g.tick(0); g.tick(110); io.down=true;
  unsigned count,ms;
  std::string last;
  while(std::cin>>ms>>count) {
    if(count) io.time=ms;
    std::string s,line;
    std::getline(std::cin,line);
    if(count==0) {
      // Inject link/permit/time faults on an enabled group.
      assert(g.active);
      if(ms==1) io.link=false;
      if(ms==2) io.down=false;
      if(ms==3) ++io.generation;
      unsigned before=io.stops;
      if(ms==4) {
        // Invalid command during motion.
        g.submit(s.c_str(),0); // intentionally malformed
      } else if(ms==5) {
        uint8_t foreign[8]={};
        assert(g.consume(0x001,foreign,8));
      } else if(ms==6) {
        // One remote message arrives twice, one is missing.
        g.submit(last.c_str(),0);
        assert(g.waiting);
        auto f=io.queued[0];
        io.respond(f.id,f.data,false);
        io.respond(f.id,f.data,false);
      } else if(ms==7) {
        g.submit(last.c_str(),0);
        assert(g.waiting);
        g.tick(g.sent+30);
      } else if(ms==8) {
        g.submit(last.c_str(),25);
      } else g.tick(ms<=3?g.sent+1:ms);
      assert(!g.busy() && io.stops==before+1);
      for(bool on:io.power) assert(!on);
      std::cout<<"STOPPED"<<std::endl;return 0;
    }
    for(unsigned i=0;i<count;i++) {
      std::getline(std::cin,line); if(i)s+='\n';s+=line;
    }
    last=s;
    routed(s);
    assert(!io.result.empty());
    std::cout<<io.result<<std::endl;
  }
  assert(!g.busy());
}
