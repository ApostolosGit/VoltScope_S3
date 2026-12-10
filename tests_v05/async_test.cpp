#include "async_archive.h"
#include <cassert>
#include <cstdio>
#include <vector>
#include <thread>
#include <atomic>
using namespace pq;
struct MemorySink:ArchiveSink{
 std::vector<std::vector<uint8_t>> files;std::vector<uint8_t> bytes;size_t limit=16000000;bool opened=false;unsigned partial=0;bool failWrites=false;
 bool open(size_t need)override{bytes.clear();return opened=need<=limit;}
 bool write(const void* p,size_t n)override{if(!opened||failWrites||n>limit-bytes.size())return false;auto* q=static_cast<const uint8_t*>(p);bytes.insert(bytes.end(),q,q+n);return true;}
 void flush()override{}
 bool close(bool ok)override{opened=false;if(ok)files.push_back(bytes);else ++partial;return ok;}
};
static MemorySink sink;static AsyncWriter writer(sink);static MultiArchive a(writer);static Engine e;static LongHistory h;
static void observe(const Engine&,Frame f){a.frame(e,f,123456,true);}
static void ev(const Event& x){a.event(x);}
static void pump(){while(writer.consume()){};}
static void reset(){assert(!writer.busy.load());a.reset();e.reset();sink.files.clear();sink.bytes.clear();sink.limit=16000000;sink.failWrites=false;}
static ArchiveHeader hd(const std::vector<uint8_t>& b){ArchiveHeader x;memcpy(&x,b.data(),sizeof x);return x;}
static ArchiveRecord tail(const std::vector<uint8_t>& b){ArchiveRecord x;memcpy(&x,b.data()+b.size()-sizeof x,sizeof x);return x;}
static int16_t normal[WIN];
static void frame(bool gap1=false,bool gap2=false){auto v=normal[e.n%WIN];e.feed({gap1?int16_t(0):v,gap2?int16_t(0):v});}
static void normalFor(uint32_t n){for(uint32_t i=0;i<n;++i){frame();if(i%128==0)pump();}pump();}
static void gapFor(uint32_t n){for(uint32_t i=0;i<n;++i){frame(true,true);if(i%128==0)pump();}pump();}
int main(){
#ifdef CUSTOM_SETTINGS
 a.quietFrames=5*FS;
 const uint32_t cap=10*FS;
#else
 const uint32_t cap=LONG_CAP;
#endif
 std::vector<Frame> buf(cap);h.bind(buf.data(),cap);e.longHistory=&h;e.observer=observe;e.eventObserver=ev;a.enabled=true;
 for(unsigned i=0;i<WIN;++i)normal[i]=lround(2300*sqrt(2.0)*sin(6.283185307179586*i/WIN));
 normalFor(1250000);assert(!writer.busy&&!a.groups&&h.count==cap);puts("PASS normal stream: no writer transaction");
 gapFor(100);normalFor(5000);gapFor(200);normalFor(a.quietFrames+cap+50000);
 assert(a.groups==1&&a.rearms==1&&sink.files.size()==1&&!a.active&&!e.triggered);auto h1=hd(sink.files[0]);auto t1=tail(sink.files[0]);assert(h1.count==cap&&h1.first+h1.count==h1.trigger&&t1.flags==COMPLETE&&t1.index-t1.arg==a.quietFrames&&t1.arg>1255100);
 gapFor(200);normalFor(a.quietFrames+10000);assert(a.groups==2&&a.rearms==2&&sink.files.size()==2);auto h2=hd(sink.files[1]);auto t2=tail(sink.files[1]);assert(h2.count==cap&&h2.first+h2.count==h2.trigger&&h2.trigger>t1.index&&t2.index-t2.arg==a.quietFrames);printf("PASS two independent groups, repeated gap merged; triggers %u %u; files %zu %zu bytes\n",h1.trigger,h2.trigger,sink.files[0].size(),sink.files[1].size());
 FILE* f=fopen("/tmp/v041_fixture.pqe","wb");assert(f);assert(fwrite(sink.files[1].data(),1,sink.files[1].size(),f)==sink.files[1].size());fclose(f);
 reset();normalFor(20000); // no consumer, force overflow
 for(unsigned i=0;i<12000;++i)frame(true,true);
 assert(a.overflows==1&&a.failed&&!a.active&&writer.busy&&writer.held);auto n=e.n;pump();assert(!writer.busy&&!writer.held&&sink.partial);frame();assert(e.n==n+1&&!h.frozen);normalFor(a.quietFrames+1000);assert(a.rearms==1);puts("PASS queue saturation: analysis continues, partial archive, automatic rearm");
 reset();sink.limit=1;normalFor(10000);gapFor(100);normalFor(1000);assert(a.failed&&!a.active&&!writer.busy);normalFor(a.quietFrames+1000);assert(a.rearms==1);puts("PASS insufficient storage: failure isolated from analysis");
 reset();normalFor(10000);gapFor(100);normalFor(500);sink.failWrites=true;normalFor(50000);assert(a.failed&&!a.active&&!writer.busy);puts("PASS mid-stream I/O failure: no successful archive");
 reset();normalFor(10000);gapFor(100);normalFor(500);a.finish(e,INPUT_END);pump();assert(sink.files.size()==1&&tail(sink.files[0]).flags==INPUT_END);puts("PASS partial input has explicit INPUT_END footer");
 reset();normalFor(10000);for(unsigned j=0;j<90;++j){gapFor(100);normalFor(1000);}normalFor(a.quietFrames+1000);assert(sink.files.size()==1&&e.dropped>0);unsigned nEvents=0;const auto& b=sink.files[0];for(size_t p=sizeof(ArchiveHeader)+hd(b).count*sizeof(Frame);p+sizeof(ArchiveRecord)<=b.size();p+=sizeof(ArchiveRecord)){ArchiveRecord r;memcpy(&r,b.data()+p,sizeof r);nEvents+=r.type==REC_EVENT;}assert(nEvents>64&&tail(b).value==0);printf("PASS event stream independent of serial preview: %u records\n",nEvents);
 reset();normalFor(1250000);std::atomic<bool> stop{false};std::thread worker([&]{while(!stop.load()||writer.pending()){if(!writer.consume())std::this_thread::yield();}});
 for(unsigned i=0;i<2000;++i){frame(i<100,i<500);if(i%32==0)std::this_thread::yield();}
 while(writer.held.load())std::this_thread::yield();
 for(uint32_t i=0;i<a.quietFrames+10000;++i){frame();if(writer.pending()>=20)while(writer.pending()>=20)std::this_thread::yield();}
 while(writer.busy.load())std::this_thread::yield();stop=true;worker.join();assert(sink.files.size()==1&&!a.overflows&&a.rearms==1);puts("PASS concurrent producer/consumer host test");
}
