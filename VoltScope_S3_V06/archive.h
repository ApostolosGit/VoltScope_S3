#pragma once
#include "engine.h"
#include <string.h>
namespace pq {
// Portable binary format, little endian. All times are relative sample indices.
struct ArchiveHeader {char magic[8]; uint32_t fs, first, count, trigger; uint64_t origin; uint32_t flags,reserved;};
struct ArchiveRecord {uint8_t type,ch,kind,flags; uint32_t index,arg,value;};
static_assert(sizeof(ArchiveHeader)==40 && sizeof(ArchiveRecord)==16,"archive layout");
enum RecType : uint8_t {REC_RMS=1, REC_RAW=2, REC_EVENT=3, REC_END=4};
enum EndReason : uint8_t {COMPLETE=1, INPUT_END=2, ABORTED=3};
constexpr uint32_t QUIET_FRAMES=120*FS, RAW_POST=FS;
inline uint32_t packed(uint16_t a,uint16_t b){return uint32_t(a)|(uint32_t(b)<<16);}
struct ArchiveSink {
 virtual bool open(size_t minimum)=0;
 virtual bool write(const void*,size_t)=0;
 virtual void flush()=0;
 virtual bool close(bool valid)=0;
 virtual ~ArchiveSink()=default;
};
struct Archive {
 ArchiveSink& sink;
 bool enabled=false,active=false,attempted=false,failed=false,finished=false;
 uint32_t trigger=0,quietSince=0,eventSeen=0,records=0;
 bool quiet=false;
 uint8_t reason=0;
 ArchiveRecord block[128]{}; size_t fill=0;
 explicit Archive(ArchiveSink& s):sink(s){}
 void reset(){if(active)finish(nullptr,ABORTED);active=attempted=failed=finished=quiet=false;trigger=quietSince=eventSeen=records=0;fill=0;reason=0;}
 void fail(){failed=true;if(active)sink.close(false);active=false;fill=0;}
 bool drain(){if(!fill)return true;if(!sink.write(block,fill*sizeof(block[0]))){fail();return false;}fill=0;return true;}
 bool add(ArchiveRecord r){if(!active)return false;block[fill++]=r;++records;return fill<128||drain();}
 bool start(const Engine& e,uint64_t origin,bool replay){
  attempted=true;trigger=e.triggerAt;
  const LongHistory* h=e.longHistory;
  if(!h||!h->capacity||!h->frozen||h->next!=trigger){failed=true;return false;}
  // Reserve prehistory, one second raw, minimum 120 seconds summaries, and FS overhead.
  size_t need=sizeof(ArchiveHeader)+size_t(h->count)*sizeof(Frame)+size_t(RAW_POST+QUIET_FRAMES/STEP)*sizeof(ArchiveRecord)+256*1024;
  if(!sink.open(need)){failed=true;return false;}active=true;
  ArchiveHeader header={{'P','Q','E','0','4','L','E','\0'},FS,h->first(),h->count,trigger,origin,replay?1u:0u,0};
  if(!sink.write(&header,sizeof header)){fail();return false;}
  // Copy via internal RAM; no write directly from PSRAM. Yield belongs to platform sink.
  Frame temp[256];
  for(uint32_t off=0;off<h->count;){uint32_t n=h->count-off;if(n>256)n=256;
   for(uint32_t i=0;i<n;++i)if(!h->get(off+i,temp[i])){fail();return false;}
   if(!sink.write(temp,n*sizeof(Frame))){fail();return false;}off+=n;
  }
  sink.flush();return true;
 }
 void events(const Engine& e){while(active&&eventSeen<e.ne){const Event& ev=e.events[eventSeen++];
  add({REC_EVENT,ev.ch,ev.kind,0,ev.start,ev.end,uint32_t(lround(ev.extreme*10))});}}
 void frame(const Engine& e,Frame f,uint64_t origin,bool replay){
  if(!enabled)return;
  if(!attempted&&e.triggered&&!start(e,origin,replay))return;
  if(!active)return;
  uint32_t i=e.n-1;
  if(i-trigger<RAW_POST)add({REC_RAW,0,0,0,i,packed(uint16_t(f.a),uint16_t(f.b)),0});
  if(active&&e.n%STEP==0){const Channel& a=e.c[0];const Channel& b=e.c[1];
   add({REC_RMS,a.state,b.state,uint8_t((a.gapQualified?1:0)|(b.gapQualified?2:0)),e.n,packed(uint16_t(lround(a.rms*10)),uint16_t(lround(b.rms*10))),0});
  }
  events(e);if(!active)return;
  const bool abnormal=e.c[0].state||e.c[1].state||e.c[0].gapQualified||e.c[1].gapQualified;
  if(abnormal)quiet=false;
  else if(!quiet){quiet=true;quietSince=e.n;}
  if(quiet&&e.n-quietSince>=QUIET_FRAMES){finish(&e,COMPLETE);return;}
  if(e.n%(5*FS)==0){if(drain())sink.flush();}
 }
 void finish(const Engine* e,uint8_t why){
  if(!active)return;
  if(e){events(*e);if(!active)return;
   for(uint8_t j=0;j<2&&active;++j){const Channel& c=e->c[j];
    if(c.gapQualified)add({REC_EVENT,uint8_t(j+1),GAP,1,c.gapStart,e->n,0});
    if(c.state)add({REC_EVENT,uint8_t(j+1),c.state,1,c.rmsStart,e->n-e->n%STEP,uint32_t(lround(c.extreme*10))});
   }
  }
  if(!active)return;
  if(!add({REC_END,0,0,why,e?e->n:0,quiet?quietSince:0,e?e->dropped:0})||!drain())return;
  sink.flush();bool ok=sink.close(true);active=false;finished=ok;failed=!ok;reason=why;
 }
};
}
