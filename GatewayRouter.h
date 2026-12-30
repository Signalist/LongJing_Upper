#pragma once
#include "CanGateway.h"

namespace UpperGateway {
enum Source : uint8_t { USB=0, Radio=1, TCP=2, Lower=3 };

// Byte streams have no ATT packet boundary. Preserve line endings, collect
// same-kind rows until the full mask, and never emit partial motion.
struct Stream {
  enum Event { None, Legacy, Group, InvalidLine };
  char row[193]{}, text[193]{};
  unsigned size=0, used=0;
  uint32_t first=0, last=0, rowStart=0, age=0;
  bool discard=false, query=false;
  void reset() {size=used=0;discard=query=false;}
  Event flush(uint32_t now) {
    if(!used) return None;
    age=now-first; used=0;
    return query ? Group : InvalidLine;
  }
  Event poll(uint32_t now) {
    if(used && (now-first>=25 || (!size && query && now-last>=6))) {
      if(size) {discard=true;size=used=0;return InvalidLine;}
      return flush(now);
    }
    if(size && now-rowStart>=200 && size>=3 && !strncmp(row,"TX,",3)) {
      size=used=0;discard=true;return InvalidLine;
    }
    return None;
  }
  Event feed(char c,uint32_t now) {
    if(c=='\r' || c=='\n') {
      if(discard) {reset();return None;}
      if(!size) return None; // includes LF after CR
      row[size]=0;
      unsigned n=size;size=0;
      if(strncmp(row,"TX,",3)) {
        if(used) {used=0;return InvalidLine;}
        memcpy(text,row,n+1); return Legacy;
      }
      if(!used) first=rowStart;
      if(n!=23 || used+24>sizeof(text)) {used=0;return InvalidLine;}
      if(used) text[used++]='\n';
      memcpy(text+used,row,24);used+=23;last=now;
      Batch b;
      if(!b.parse(text,true)) {used=0;return InvalidLine;}
      query=b.kind==Refresh || b.kind==Register;
      if(b.mask==(b.rid==9?7u:31u)) {
        age=now-first;used=0;
        return age>=25?InvalidLine:Group;
      }
      return None;
    }
    if(discard) return None;
    if(!c || size>=sizeof(row)-1) {size=used=0;discard=true;return InvalidLine;}
    if(!size) rowStart=now;
    row[size++]=c;
    return None;
  }
};

// Session identity is (source, connection generation). Pin the entire
// preflight as well as the enabled interval to one identity.
template<class IO> struct Router : Gateway<IO> {
  using Base=Gateway<IO>;
  using Base::io;
  explicit Router(IO& port):Base(port){}
  unsigned nativeMask=0;
  bool reserved() const {return this->busy() || this->checked || this->ready;}
  bool blocked(uint8_t source) const {
    return nativeMask || (reserved() && source!=io.source);
  }
  void submitFrom(uint8_t source,const char* text,uint32_t age) {
    this->tick(io.now());
    if(blocked(source)) {io.reject(source,"BUSY");return;}
    if(source!=io.source) {
      this->ready=false;this->checked=0;
      io.source=source;
    }
    if(!io.connected()) return;
    if(age>=25) {
      if(reserved()) this->cancel("STALE");
      else io.reject(source,"STALE");
      return;
    }
    Base::submit(text,age);
  }
  void malformed(uint8_t source) {
    if(reserved() && io.source==source) this->cancel("INVALID_GROUP");
    else io.reject(source,"INVALID_GROUP");
  }
  // Native Lower frames are already on the motor bus. Never mirror them.
  // Return false to allow the original local MIT/0x590 handlers to run.
  bool consume(unsigned id,const uint8_t* d,unsigned len) {
    if(id==0x590) return false; // text fragments arbitrate only once reassembled
    if(this->busy()) return this->reply(id,d,len,false);
    this->ready=false;this->checked=0;
    if(len==8) {
      unsigned n=id&255;
      if(n>=1 && n<=5 && id<=0x305) {
        int op=id<256?UpperMit::special(d):-1;
        if(op==UpperMit::Disable) nativeMask&=~(1u<<(n-1));
        else if(op<0 || op==UpperMit::Enable || op==UpperMit::Damping) nativeMask|=1u<<(n-1);
      } else if(id>=17 && id<=19 && (d[0]&15)==id-16 &&
                !(d[1]==0 && (d[2]==0x33 || d[2]==0x55))) {
        unsigned bit=1u<<(id-17);
        if(d[0]>>4) nativeMask|=bit;
        else nativeMask&=~bit;
      }
    }
    return false;
  }
};
} // namespace UpperGateway
