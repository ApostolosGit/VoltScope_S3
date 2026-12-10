#pragma once
#include <stdint.h>
#include <math.h>
#include <stddef.h>
#include <new>

namespace pq {
constexpr uint32_t FS=10000, DT_US=100, WIN=200, STEP=100;
constexpr uint32_t GAP_MIN=21; // strictly greater than 2 ms
constexpr int16_t LOW=325; // 32.5 virtual volts, in decivolts
constexpr uint32_t PRE=1000, POST=2000;
struct Frame { int16_t a,b; }; // centered synthetic values, 0.1 virtual V
static_assert(sizeof(Frame)==4,"Frame must occupy four bytes");
constexpr uint32_t LONG_SECONDS=120, LONG_CAP=FS*LONG_SECONDS;
// Storage is supplied by the platform; on S3 it is allocated in PSRAM.
// This ring preserves the samples strictly before the first qualified trigger.
struct LongHistory {
  Frame* data=nullptr;
  uint32_t capacity=0, head=0, count=0, next=0;
  bool frozen=false;
  void bind(Frame* ptr,uint32_t cap){data=ptr;capacity=ptr?cap:0;clear();}
  void clear(){head=count=next=0;frozen=false;}
  void push(Frame f){
    if(!capacity||frozen)return;
    data[head]=f;
    if(++head==capacity)head=0;
    if(count<capacity)++count;
    ++next;
  }
  void freeze(){if(capacity)frozen=true;}
  uint32_t first() const {return next-count;}
  bool get(uint32_t offset,Frame& out) const {
    if(offset>=count||!capacity)return false;
    uint32_t oldest=(head+capacity-count)%capacity;
    out=data[(oldest+offset)%capacity];return true;
  }
};
struct Event { uint8_t ch, kind; uint32_t start,end; float extreme; };
enum Kind : uint8_t { GAP=1,SAG=2,SWELL=3,RMS_LOSS=4 };
inline const char* name(uint8_t k) { switch(k){case GAP:return "GAP";case SAG:return "SAG";case SWELL:return "SWELL";case RMS_LOSS:return "RMS_LOSS";default:return "NORMAL";} }
struct Channel {
  int32_t ring[WIN]{}; int64_t sum=0; uint32_t pos=0, count=0;
  uint32_t gapStart=0,rmsStart=0; bool low=false, gapQualified=false;
  uint8_t state=0; float extreme=0,rms=0;
};
struct Engine {
  LongHistory* longHistory=nullptr;
  void (*observer)(const Engine&,Frame)=nullptr;
  void (*eventObserver)(const Event&)=nullptr;
  Channel c[2]{}; Event events[64]{}; uint32_t n=0, ne=0, dropped=0;
  Frame history[PRE]{}; Frame trace[PRE+POST]{};
  uint32_t traceN=0, traceFirst=0, triggerAt=0; bool triggered=false;
  void reset(){
    LongHistory* saved=longHistory; auto callback=observer; auto eventCallback=eventObserver;
    this->~Engine(); new (this) Engine();
    longHistory=saved; observer=callback; eventObserver=eventCallback;
    if(saved)saved->clear();
  }
  void emit(uint8_t ch,uint8_t kind,uint32_t start,uint32_t end,float extreme){
    Event ev{ch,kind,start,end,extreme};
    if(ne<64) events[ne++]=ev; else ++dropped;
    if(eventObserver)eventObserver(ev);
  }
  void trigger(){
    if(triggered)return;
    triggered=true; triggerAt=n; traceN=0;
    if(longHistory)longHistory->freeze();
    uint32_t have=n<PRE?n:PRE; traceFirst=n-have;
    for(uint32_t i=0;i<have;++i)trace[traceN++]=history[(traceFirst+i)%PRE];
  }
  void update(Channel& x,uint8_t ch,int16_t v){
    bool islow=(v>=-LOW && v<=LOW);
    if(islow){
      if(!x.low){x.low=true;x.gapStart=n;x.gapQualified=false;}
      if(!x.gapQualified && n-x.gapStart+1>=GAP_MIN){x.gapQualified=true;trigger();}
    }else if(x.low){
      if(x.gapQualified)emit(ch,GAP,x.gapStart,n,0);
      x.low=false;x.gapQualified=false;
    }
    int32_t q=int32_t(v)*v;
    x.sum+=int64_t(q)-x.ring[x.pos]; x.ring[x.pos]=q;
    x.pos=(x.pos+1)%WIN; if(x.count<WIN)++x.count;
    if(x.count==WIN && (n+1)%STEP==0){
      x.rms=sqrt(double(x.sum)/WIN)/10.0;
      uint8_t k=x.rms<23?RMS_LOSS:x.rms<150?SAG:x.rms>270?SWELL:0;
      uint32_t stamp=n+1; // right edge of RMS window, exclusive
      if(k!=x.state){
        if(x.state)emit(ch,x.state,x.rmsStart,stamp,x.extreme);
        x.state=k;x.rmsStart=stamp;x.extreme=x.rms;
        if(k)trigger();
      }else if(k){
        if((k==SWELL && x.rms>x.extreme)||(k!=SWELL && x.rms<x.extreme)) x.extreme=x.rms;
      }
    }
  }
  void feed(Frame f){
    update(c[0],1,f.a);update(c[1],2,f.b);
    if(triggered && n-triggerAt<POST && traceN<PRE+POST)trace[traceN++]=f;
    history[n%PRE]=f;
    if(longHistory)longHistory->push(f);
    ++n;
    if(observer)observer(*this,f);
  }
};
struct Scenario { const char* label; uint32_t a0,a1,b0,b1; float aRms; uint32_t total; };
// Times in synthetic samples; no real acquisition or GPIO operations.
constexpr Scenario CASES[]={
 {"NORMAL",0,0,0,0,230,30000},
 {"GAP_10MS",10025,10125,10150,1810150,0,1815150},
 {"GAP_20MS",10025,10225,10250,1810250,0,1815250},
 {"SAG_140V",10025,11025,10300,1810300,140,1815300},
 {"SWELL_285V",10025,11025,10300,1810300,285,1815300},
 {"TELE_ONLY",0,0,10025,1810025,230,1815025}
};
constexpr Scenario EXTRA_CASES[]={
 {"FULL_PREHISTORY_10MS",1250025,1250125,1250150,1252150,0,1255150},
 {"WRAP_NORMAL",0,0,0,0,230,1250000}
};
constexpr size_t CASE_COUNT=sizeof(CASES)/sizeof(CASES[0]);
inline void run(Engine& e,const Scenario& s,void(*yieldFn)()=nullptr){
  e.reset();
  // Repeating sine table speeds up long synthetic events.
  int16_t normal[WIN], changed[WIN];
  for(uint32_t i=0;i<WIN;++i){double u=1.4142135623730951*sin(6.283185307179586*i/WIN)*10;normal[i]=lround(230*u);changed[i]=lround(s.aRms*u);}
  for(uint32_t i=0;i<s.total;++i){uint32_t p=i%WIN;
    e.feed({(i>=s.a0&&i<s.a1)?changed[p]:normal[p],(i>=s.b0&&i<s.b1)?int16_t(0):normal[p]});
    if(yieldFn && i%128==0)yieldFn();
  }
}
}
