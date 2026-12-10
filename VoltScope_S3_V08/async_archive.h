#pragma once
#include "archive.h"
#include "clock_meta.h"
#include "crc32.h"
#include <atomic>
namespace pq {
// Single producer / single consumer. Fixed internal-RAM queue; never wait in feed().
// Only the consumer calls ArchiveSink. A frozen snapshot stays immutable until released.
class AsyncWriter {
public:
 static constexpr unsigned Q=32, B=128;
 enum Op:uint8_t { BEGIN, DATA, FLUSH, END };
 struct Item { Op op; bool valid; uint16_t n; uint8_t reason; size_t minimum; ArchiveHeader header; LongHistory snapshot; ArchiveRecord data[B]; };
 explicit AsyncWriter(ArchiveSink& s):sink(s){}
 std::atomic<bool> busy{false}, held{false}, ioFailed{false};
 std::atomic<uint32_t> committed{0}, errors{0}, lastReason{0}, highWater{0};
 unsigned pending()const {return (wr.load(std::memory_order_acquire)+Q-rd.load(std::memory_order_acquire))%Q;}
 bool begin(const LongHistory& h,ArchiveHeader header,size_t minimum){
  if(busy.load()||!h.frozen||pending()!=0)return false;
  Item* p=slot(2);if(!p)return false;
  p->op=BEGIN;p->minimum=minimum;p->header=header;p->snapshot=h;
  ioFailed.store(false);held.store(true);busy.store(true);publish();return true;
 }
 bool data(const ArchiveRecord* r,uint16_t n){
  if(!n||n>B||!busy.load()||ioFailed.load())return false;
  Item* p=slot(2);if(!p)return false;p->op=DATA;p->n=n;memcpy(p->data,r,n*sizeof(*r));publish();return true;
 }
 bool flush(){Item* p=slot(2);if(!p)return false;p->op=FLUSH;publish();return true;}
 // One reserved slot ensures END can be queued even after overflow.
 bool end(bool valid,uint8_t reason){Item* p=slot(1);if(!p)return false;p->op=END;p->valid=valid;p->reason=reason;publish();return true;}
 bool consume(){
  const unsigned r=rd.load(std::memory_order_relaxed);
  if(r==wr.load(std::memory_order_acquire))return false;
  Item& p=queue[r];bool ending=false,success=false;uint8_t reason=0;
  switch(p.op){
   case BEGIN:{
    crc.reset();footerSeen=false;opened=sink.open(p.minimum);ok=opened;
    if(ok)ok=writeChecked(&p.header,sizeof p.header);
    Frame tmp[256];
    for(uint32_t off=0;ok&&off<p.snapshot.count;){
     uint32_t n=p.snapshot.count-off;if(n>256)n=256;
     for(uint32_t i=0;i<n;++i)if(!p.snapshot.get(off+i,tmp[i])){ok=false;break;}
     if(ok)ok=writeChecked(tmp,n*sizeof(Frame));off+=n;
    }
    // All reads from PSRAM snapshot finished, regardless of I/O result.
    held.store(false,std::memory_order_release);if(ok)sink.flush();break;
   }
   case DATA: if(ok){
    // END must be last. CRC covers header, prehistory, all records and first 12 bytes of footer.
    if(footerSeen||!p.n){ok=false;break;}
    for(unsigned i=0;i<p.n;++i){if(p.data[i].type==REC_END){
     if(i+1!=p.n){ok=false;break;}
     size_t prefix=i*sizeof(ArchiveRecord)+offsetof(ArchiveRecord,value);
     crc.update(p.data,prefix);p.data[i].value=crc.value();footerSeen=true;
    }}
    if(ok)ok=footerSeen?sink.write(p.data,p.n*sizeof(ArchiveRecord)):writeChecked(p.data,p.n*sizeof(ArchiveRecord));
   }break;
   case FLUSH: if(ok)sink.flush();break;
   case END: {
    bool requested=ok&&p.valid&&footerSeen; if(opened){if(requested)sink.flush();success=sink.close(requested)&&requested;}
    opened=false;reason=p.reason;ending=true;break;
   }
  }
  if(!ok)ioFailed.store(true);
  rd.store((r+1)%Q,std::memory_order_release);
  if(ending){lastReason.store(reason);if(success)++committed;else ++errors;busy.store(false,std::memory_order_release);}
  return true;
 }
private:
 Crc32 crc;bool footerSeen=false;
 bool writeChecked(const void* p,size_t n){crc.update(p,n);return sink.write(p,n);}
 ArchiveSink& sink; Item queue[Q]{}; std::atomic<unsigned> wr{0},rd{0}; bool ok=false,opened=false;
 Item* slot(unsigned reserve){unsigned w=wr.load(std::memory_order_relaxed),r=rd.load(std::memory_order_acquire);unsigned free=(r+Q-w-1)%Q;return free>=reserve?&queue[w]:nullptr;}
 void publish(){unsigned w=wr.load(std::memory_order_relaxed);wr.store((w+1)%Q,std::memory_order_release);unsigned p=pending();if(p>highWater.load())highWater.store(p);}
};

// Runs on the source/analysis task only. Frame indices remain absolute across groups.
struct MultiArchive {
 AsyncWriter& writer; bool enabled=false,active=false,attempted=false,quiet=false,failed=false;
 uint32_t trigger=0,quietSince=0,records=0,groups=0,missed=0,overflows=0,resumes=0,rearms=0,historySkipped=0;
 uint8_t reason=0; ArchiveRecord block[128]{}; uint16_t fill=0; uint32_t groupEventCount=0;
 uint32_t quietFrames=30*FS; // set from validated settings between sessions
 ClockStamp (*clockStamp)()=nullptr;
 explicit MultiArchive(AsyncWriter& w):writer(w){}
 void reset(){active=attempted=quiet=failed=false;trigger=quietSince=records=groups=missed=overflows=resumes=rearms=historySkipped=0;fill=0;reason=0;groupEventCount=0;}
 void resume(Engine& e){
  auto* h=e.longHistory;if(!enabled||!h||!h->frozen||writer.held.load(std::memory_order_acquire))return;
  // The snapshot is released. During its ownership we intentionally did not overwrite it.
  historySkipped+=e.n-h->next;h->clear();h->next=e.n;++resumes;
 }
 void abort(){if(active){writer.end(false,ABORTED);active=false;}fill=0;failed=true;reason=ABORTED;}
 bool drain(){if(!fill)return true;if(!writer.data(block,fill)){if(!writer.ioFailed.load())++overflows;abort();return false;}fill=0;return true;}
 bool add(ArchiveRecord r){if(!active)return false;block[fill++]=r;++records;return fill<128||drain();}
 void event(const Event& ev){if(active){++groupEventCount;add({REC_EVENT,ev.ch,ev.kind,0,ev.start,ev.end,uint32_t(lround(ev.extreme*10))});}}
 void start(Engine& e,uint64_t origin,bool replay){
  attempted=true;trigger=e.triggerAt;groupEventCount=0;records=0;fill=0;failed=false;quiet=false;reason=0;
  const auto* h=e.longHistory;
  if(!h||!h->capacity||!h->frozen||h->next!=trigger){++missed;failed=true;return;}
  size_t need=sizeof(ArchiveHeader)+size_t(h->count)*sizeof(Frame)+size_t(RAW_POST+quietFrames/STEP)*sizeof(ArchiveRecord)+256*1024;
  ArchiveHeader header={{'P','Q','E','0','7','L','E','\0'},FS,h->first(),h->count,trigger,origin,(replay?1u:0u)|CRC_FLAG,0};
  if(clockStamp){ClockStamp stamp=clockStamp();header.flags|=stamp.flags;header.reserved=stamp.seconds;}
  if(!writer.begin(*h,header,need)){++missed;failed=true;return;}active=true;++groups;
 }
 void finish(Engine& e,uint8_t why){
  if(!active)return;
  for(uint8_t j=0;j<2&&active;++j){const Channel& c=e.c[j];
   if(c.gapQualified)add({REC_EVENT,uint8_t(j+1),GAP,1,c.gapStart,e.n,0});
   if(c.state)add({REC_EVENT,uint8_t(j+1),c.state,1,c.rmsStart,e.n-e.n%STEP,uint32_t(lround(c.extreme*10))});
  }
  if(!active)return;
  // Event records are streamed, independent of the 64-entry serial preview.
  if(!add({REC_END,0,0,why,e.n,quiet?quietSince:0,0})||!drain())return;
  writer.end(true,why);active=false;reason=why;
 }
 void frame(Engine& e,Frame f,uint64_t origin,bool replay){
  if(!enabled)return;
  if(!attempted&&e.triggered)start(e,origin,replay);
  if(!attempted)return;
  if(active&&writer.ioFailed.load())abort();
  if(active){uint32_t i=e.n-1;
   if(i-trigger<RAW_POST)add({REC_RAW,0,0,0,i,packed(uint16_t(f.a),uint16_t(f.b)),0});
   if(active&&e.n%STEP==0){const Channel& a=e.c[0];const Channel& b=e.c[1];
    add({REC_RMS,a.state,b.state,uint8_t((a.gapQualified?1:0)|(b.gapQualified?2:0)),e.n,packed(uint16_t(lround(a.rms*10)),uint16_t(lround(b.rms*10))),0});}
   if(active&&e.n%(5*FS)==0&&drain()&&!writer.flush()){++overflows;abort();}
  }
  resume(e);
  const bool abnormal=e.c[0].state||e.c[1].state||e.c[0].gapQualified||e.c[1].gapQualified;
  if(abnormal)quiet=false;else if(!quiet){quiet=true;quietSince=e.n;}
  if(quiet&&e.n-quietSince>=quietFrames){
   finish(e,COMPLETE);attempted=false;quiet=false;++rearms;e.triggered=false;
   // Keep the RMS filters, sample index and serial event preview. Never reset time.
  }
 }
};
}
