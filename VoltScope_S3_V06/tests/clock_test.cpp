#include "async_archive.h"
#include <cassert>
#include <cstdio>
#include <cstring>
using namespace pq;
struct Sink:ArchiveSink{
 ArchiveHeader header{};bool first=true;
 bool open(size_t)override{first=true;return true;}
 bool write(const void* p,size_t n)override{if(first){assert(n==sizeof header);memcpy(&header,p,n);first=false;}return true;}
 void flush()override{}
 bool close(bool valid)override{return valid;}
};
static ClockStamp nowStamp;
static ClockStamp getStamp(){return nowStamp;}
static Sink sink;static AsyncWriter writer(sink);static MultiArchive a(writer);static Engine e;static LongHistory h;
static void run(ClockStamp stamp,bool replay){
 Frame buf[4]{};h.bind(buf,4);e.longHistory=&h;e.reset();a.reset();a.enabled=true;a.clockStamp=getStamp;
 h.push({1,2});h.freeze();e.triggerAt=1;e.n=2;nowStamp=stamp;
 a.start(e,1234567,replay);assert(a.active);writer.consume();
 assert(sink.header.origin==1234567&&sink.header.trigger==1&&sink.header.count==1&&sink.header.first==0);
 assert(sink.header.reserved==stamp.seconds&&sink.header.flags==(stamp.flags|(replay?1u:0u)));
 nowStamp=makeClockStamp(1780000100,CLOCK_NTP); // subsequent clock changes cannot alter the header
 a.finish(e,COMPLETE);while(writer.consume()){};
 assert(!writer.busy.load()&&sink.header.reserved==stamp.seconds);
}
int main(){
 assert(!validUtc(0)&&!validUtc(uint64_t(UTC_MAX)+1)&&validUtc(UTC_MIN)&&validUtc(UTC_MAX));
 assert(makeClockStamp(1780000000,CLOCK_UNKNOWN).seconds==0);
 assert(stampSource(1780000000,3)==CLOCK_BROWSER&&stampSource(1780000000,4)==CLOCK_NTP);
 assert(stampSource(1780000000,6)==CLOCK_UNKNOWN&&stampSource(1,2)==CLOCK_UNKNOWN);
 run({},false);run(makeClockStamp(1780000000,CLOCK_BROWSER),true);run(makeClockStamp(1780000000,CLOCK_NTP),false);
 puts("PASS UTC validation, legacy flags, archive header snapshot, replay origin preservation, clock change isolation");
}
