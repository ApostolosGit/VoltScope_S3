#include "validation.h"
#include "async_archive.h"
#include "packed_sink.h"
#include "importer.h"
#include "settings.h"
#include <cassert>
#include <cstdio>
#include <chrono>
#include <vector>
using namespace pq;
struct Sink:ArchiveSink{
 size_t limit=16000000,written=0;bool committed=false;unsigned commits=0;
 bool open(size_t need)override{written=0;committed=false;return need<=limit;}
 bool write(const void*,size_t n)override{if(n>limit-written)return false;written+=n;return true;}
 void flush()override{}bool close(bool valid)override{committed=valid;if(valid)++commits;return valid;}
};
static Sink sink;static PackedSink zipSink(sink);static AsyncWriter writer(zipSink);static MultiArchive a(writer);static Engine e;static LongHistory h;
static void observe(const Engine&,Frame f){a.frame(e,f,0,false);}
static void ev(const Event& x){a.event(x);}
static void pump(){while(writer.consume()){};}
static int16_t wave[WIN];
static void feed(uint32_t n,bool gap=false,bool service=true){for(uint32_t i=0;i<n;++i){auto v=wave[e.n%WIN];e.feed({gap?int16_t(0):v,gap?int16_t(0):v});if(service&&i%128==0)pump();}if(service)pump();}
static void reset(){assert(!writer.busy.load());a.reset();e.reset();sink.limit=16000000;a.enabled=true;a.quietFrames=5*FS;}
int main(){
 auto start=std::chrono::steady_clock::now();auto v=validate();assert(v.pass());double sec=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();printf("PASS isolated self-test: %u frames, %.3f ms host elapsed (includes codec and setup)\n",v.frames,sec*1000);
 Settings cfg;assert(cfg.valid());cfg.pre=120;cfg.post=120;cfg.duration=600;assert(cfg.valid());cfg.pre=121;assert(!cfg.valid());
 Importer im(e);im.begin();assert(!im.row("1000,1.0,-1.0"));assert(im.row("1000,1,1")&&im.row("1200,1,1")&&im.row("1100,nan,1")&&im.row("1100,3276.8,1"));assert(e.n==1&&!im.row("1100,2,2")&&e.n==2);im.finish();puts("PASS settings bounds, duplicate/missing/invalid CSV rows, recovery on correct row");
 std::vector<Frame> buf(5*FS);h.bind(buf.data(),buf.size());e.longHistory=&h;e.observer=observe;e.eventObserver=ev;for(unsigned i=0;i<WIN;++i)wave[i]=lround(2300*sqrt(2.0)*sin(6.283185307179586*i/WIN));
 reset();feed(6*FS);assert(!writer.busy&&!a.groups);unsigned before=sink.commits;for(unsigned i=0;i<50;++i){feed(100,true);feed(6*FS);}assert(a.groups==50&&a.rearms==50&&sink.commits-before==50&&!a.missed&&!a.overflows);puts("PASS 50 independent synthetic groups, rearm and commit");
 reset();feed(6*FS);feed(100,true);feed(2*FS);feed(200,true);feed(6*FS);assert(a.groups==1&&a.rearms==1);puts("PASS repeated anomaly merged into one group");
 reset();feed(6*FS);feed(12000,true,false);assert(a.overflows==1&&a.failed);pump();assert(!writer.busy&&!sink.committed);feed(6*FS);assert(a.rearms==1);puts("PASS stalled consumer, queue overflow, no false commit, rearm");
 reset();sink.limit=1;feed(6*FS);feed(100,true);feed(6*FS);assert(a.failed&&!writer.busy&&!sink.committed&&a.rearms==1);puts("PASS storage admission failure isolated");
 reset();feed(6*FS);feed(100,true);sink.limit=sink.written;feed(2*FS);assert(a.failed&&!writer.busy&&!sink.committed);feed(6*FS);assert(a.rearms==1);puts("PASS write failure after admission, no false commit");
}
