#pragma once
#include "DamiaoProtocol.h"
#include <cstring>

// Only the existing worksheet TX/RX lines cross the link. Validate the complete
// batch before doing I/O. One outstanding transaction, one reply per node.
namespace UpperGateway {
enum Kind { Invalid, Refresh, Register, Enable, Drive, Disable };
struct Frame { unsigned id; uint8_t data[8]; };
inline int hex(char c) {
  if (c>='0' && c<='9') return c-'0';
  if (c>='A' && c<='F') return c-'A'+10;
  if (c>='a' && c<='f') return c-'a'+10;
  return -1;
}
struct Batch {
  Frame tx[5]{};
  Kind kind=Invalid;
  unsigned mask=0, rid=0;
  bool parse(const char* p, bool partial=false) {
    mask=rid=0; kind=Invalid;
    while (*p) {
      if (strlen(p)<23 || strncmp(p,"TX,",3) || p[6]!=',') return false;
      Frame f{};
      for (int i=3;i<23;i++) {
        if (i==6) continue;
        int v=hex(p[i]);
        if (v<0) return false;
        if (i<6) f.id=f.id*16+v;
        else { auto& b=f.data[(i-7)/2]; b=uint8_t(b*16+v); }
      }
      unsigned n=f.id;
      Kind k=Invalid;
      if (n==0x7ff) {
        n=f.data[0];
        if (f.data[1] || f.data[4] || f.data[5] || f.data[6] || f.data[7]) return false;
        if (f.data[2]==0xcc && !f.data[3]) k=Refresh;
        if (f.data[2]==0x33) {
          unsigned r=f.data[3];
          if (r!=9 && r!=10 && r!=21 && r!=22 && r!=23) return false;
          if ((r==9 && n>3) || (mask && r!=rid)) return false;
          rid=r; k=Register;
        }
      } else {
        int op=UpperMit::special(f.data);
        if (op==0xfc) k=Enable;
        if (op==0xfd) k=Disable;
        if (op<0) k=Drive;
      }
      if (n<1 || n>5 || k==Invalid || (mask && k!=kind) || (mask & (1u<<(n-1)))) return false;
      kind=k; mask|=1u<<(n-1); tx[n-1]=f;
      p+=23;
      if (!*p) break;
      if (*p=='\r') ++p;
      if (*p++!='\n' || !*p) return false;
    }
    return mask && (partial || kind==Refresh || kind==Register || mask==31);
  }
};
inline void line(char* out,unsigned n,const uint8_t* d) {
  const char* alphabet="0123456789ABCDEF";
  memcpy(out,"RX,010,",7); out[5]=char('0'+n);
  for(int i=0;i<8;i++) {
    out[7+2*i]=alphabet[d[i]>>4]; out[8+2*i]=alphabet[d[i]&15];
  }
  out[23]=0;
}

// Hardware adapter supplies local MIT loopback and nonblocking TWAI writes.
// No trajectory generation, interpolation or gravity model on the board.
template<class IO> struct Gateway {
  IO& io;
  explicit Gateway(IO& port):io(port){}
  Batch batch;
  uint8_t rx[5][8]{};
  unsigned received=0, checked=0;
  uint32_t epoch=0, sent=0, lastRead=0, checkStart=0, releasedAt=0;
  bool active=false, waiting=false, local=false, ready=false, released=false, up=false;
  float wristRange[2]={10,10};
  bool busy() const {return waiting || active;}
  void cancel(const char* reason) {
    bool stop=active;
    active=waiting=local=ready=false; checked=0;
    if (stop) {
      up=released=false;
      io.stop(); // Clear queued motion, sleep both wrists, attempt FD on 1..3.
    }
    if (io.connected() && epoch==io.epoch()) io.error(reason);
  }
  void tick(uint32_t now) {
    if (!io.button()) {
      if (!up) {up=true; releasedAt=now;}
      if (now-releasedAt>=100) released=true;
    } else up=false;
    if (!io.connected() || io.epoch()!=epoch) {
      if (busy()) cancel("LINK");
      checked=0; ready=false;
      return;
    }
    if (!busy() && checked && now-checkStart>=3000) {checked=0;ready=false;}
    if (active && (!io.permit() || now-sent>=30)) cancel("INTERLOCK_OR_TIMEOUT");
    else if (waiting && now-sent>=30) cancel("RX_TIMEOUT");
  }
  bool safeDrive() const {
    for (int i=0;i<5;i++) {
      auto c=UpperMit::unpack(batch.tx[i].data,12.5f,30,i<3?10:wristRange[i-3]);
      float p=UpperMit::decode((unsigned(rx[i][1])<<8)|rx[i][2],-12.5f,12.5f,16);
      const float kpMax[]={8,30,20,2,1}, kdMax[]={2,2,2,.03f,.05f};
      const float maxTau[]={10,10,10,.14f,.03f};
      if (fabsf(c.p-p)>.201f || c.v!=0 || c.kp>kpMax[i]+.001f || c.kd>kdMax[i]+.001f ||
          fabsf(c.torque)>maxTau[i]+1e-6f || !io.inBounds(i,c.p)) return false;
    }
    return true;
  }
  void submit(const char* text,uint32_t queuedMs) {
    uint32_t now=io.now();
    tick(now);
    if (!io.connected()) return;
    if (!busy()) epoch=io.epoch();
    if (waiting || !batch.parse(text)) {cancel("INVALID_OR_BUSY");return;}
    Kind k=batch.kind;
    if (active && k!=Drive && k!=Disable) {cancel("BUSY");return;}
    if (k==Enable) {
      if (!ready || checked!=31 || !released || !io.permit() ||
          now-lastRead>=100 || now-checkStart>=3000 || queuedMs>=25 || !io.asleep()) {
        cancel("INTERLOCK");return;
      }
      ready=released=false; active=true;
    } else if (k==Drive) {
      if (!active || queuedMs>=25 || !safeDrive()) {cancel("DRIVE");return;}
    } else if (k==Disable) {
      if (!active) {cancel("INACTIVE");return;}
    } else {
      ready=false;
      if (k==Register && batch.rid==10) {checked=0;checkStart=now;}
    }
    received=0; waiting=true;
    // Local wake can take tens of ms. Do it before enabling any remote node.
    local=true;
    for(int i=3;i<5;i++) if (batch.mask & (1u<<i)) {
      const Frame& f=batch.tx[i];
      if (active && k!=Disable && !io.permit()) {cancel("INTERLOCK");return;}
      io.wrist(f.id,f.data);
      if (!waiting) return;
      if (!(received & (1u<<i))) {cancel("WRIST");return;}
    }
    local=false;
    if (!io.connected() || epoch!=io.epoch() || (active && k!=Disable && !io.permit())) {
      cancel("INTERLOCK");return;
    }
    sent=io.now();
    if (k==Drive && sent-now+queuedMs>=25) {cancel("STALE");return;}
    for(int i=0;i<3;i++) if(batch.mask & (1u<<i)) {
      const Frame& f=batch.tx[i];
      if(!io.send(f.id,f.data)) {cancel("TX");return;}
    }
    if(received==batch.mask) finish();
  }
  bool reply(unsigned id,const uint8_t* d,unsigned len,bool fromWrist) {
    if (!busy()) return false;
    if (!waiting || id<17 || id>21 || len!=8 || (id>=20)!=fromWrist ||
        (!fromWrist && io.now()-sent>=30)) {cancel("CONFLICT");return true;}
    unsigned i=id-17, bit=1u<<i;
    if (!(batch.mask&bit) || (received&bit) || (d[0]&15)!=i+1) {cancel("CONFLICT");return true;}
    if (batch.kind==Register) {
      uint32_t u; float value;
      memcpy(&u,d+4,4); memcpy(&value,d+4,4);
      unsigned r=batch.rid;
      bool ok=r==9?u!=0:r==10?u==1:r==21?value==12.5f:r==22?value==30:
          value==10 || (i>=3 && value==.5f);
      if (d[0]!=i+1 || d[1] || d[2]!=0x33 || d[3]!=r || !ok) {
        cancel("CONFIG");return true;
      }
      if(r==23 && i>=3) wristRange[i-3]=value;
    } else {
      unsigned state=d[0]>>4;
      bool on=batch.kind==Enable || batch.kind==Drive;
      if ((!state && !d[1] && (d[2]==0x33 || d[2]==0x55)) ||
          (batch.kind!=Refresh && state!=unsigned(on)) ||
          (on && (d[6]>=60 || d[7]>=60))) {cancel("STATE");return true;}
    }
    memcpy(rx[i],d,8); received|=bit;
    if (!fromWrist && received==batch.mask) finish();
    return true;
  }
  void finish() {
    waiting=false;
    if (batch.kind==Register && batch.mask==(batch.rid==9?7u:31u)) {
      unsigned r=batch.rid;
      checked|=1u<<(r==10?0:r==9?1:r-19);
    }
    if (batch.kind==Refresh && batch.mask==31 && checked==31) {
      ready=true; lastRead=io.now();
      for(int i=0;i<5;i++) {
        auto d=rx[i];
        float v=UpperMit::decode((unsigned(d[3])<<4)|(d[4]>>4),-30,30,12);
        if ((d[0]>>4) || d[6]>=60 || d[7]>=60 || fabsf(v)>.06f) ready=false;
      }
    }
    if (batch.kind==Disable) {active=ready=released=up=false; checked=0;}
    char msg[120]; int used=0;
    for(int i=0;i<5;i++) if(received & (1u<<i)) {
      if(used) msg[used++]='\n';
      line(msg+used,i+1,rx[i]); used+=23;
    }
    if (io.connected() && epoch==io.epoch()) io.notify(msg);
    else cancel("LINK");
  }
};
} // namespace UpperGateway
