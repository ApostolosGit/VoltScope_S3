#include "async_archive.h"
#include "settings.h"
#include <cassert>
#include <cstdio>
#include <vector>
using namespace pq;
struct Sink:ArchiveSink{std::vector<uint8_t> b;bool closed=false;bool open(size_t n)override{assert(n<13565952);b.clear();return true;}bool write(const void* p,size_t n)override{auto* q=static_cast<const uint8_t*>(p);b.insert(b.end(),q,q+n);return true;}void flush()override{}bool close(bool ok)override{return closed=ok;}};
static Sink sink;static AsyncWriter writer(sink);static MultiArchive a(writer);static Engine e;static LongHistory h;
static void pump(){while(writer.consume()){};}
static void obs(const Engine&,Frame f){a.frame(e,f,0,false);}
static void evt(const Event& ev){a.event(ev);}
int main(){Settings s;std::vector<Frame> buf(s.pre*FS);h.bind(buf.data(),buf.size());e.longHistory=&h;e.observer=obs;e.eventObserver=evt;a.enabled=true;a.quietFrames=s.post*FS;
uint32_t first=(s.pre+1)*FS+25,b0=first+125,b1=b0+s.duration*FS;Scenario sim={"CONFIGURED_ARCHIVE",first,first+100,b0,b1,0,b1+a.quietFrames+2*FS};run(e,sim,pump);pump();assert(sink.closed&&a.rearms==1&&writer.committed==1&&!a.overflows&&!a.missed);ArchiveHeader hd;ArchiveRecord tail;memcpy(&hd,sink.b.data(),sizeof hd);memcpy(&tail,sink.b.data()+sink.b.size()-sizeof tail,sizeof tail);assert(hd.count==300000&&tail.type==REC_END&&tail.flags==COMPLETE&&tail.index-tail.arg==300000);bool gap=false;for(size_t p=sizeof hd+hd.count*sizeof(Frame);p+sizeof(ArchiveRecord)<=sink.b.size();p+=sizeof(ArchiveRecord)){ArchiveRecord r;memcpy(&r,sink.b.data()+p,sizeof r);if(r.type==REC_EVENT&&r.ch==2&&r.kind==GAP){assert(r.arg-r.index>=300*FS-10&&r.arg-r.index<=300*FS+10);gap=true;}}assert(gap);FILE* f=fopen("/tmp/vs05_default.pqe","wb");assert(f);assert(fwrite(sink.b.data(),1,sink.b.size(),f)==sink.b.size());fclose(f);printf("PASS 30/30/300 demo: %zu bytes, pre=%u, post=%u, committed=%u\n",sink.b.size(),hd.count,tail.index-tail.arg,writer.committed.load());}
