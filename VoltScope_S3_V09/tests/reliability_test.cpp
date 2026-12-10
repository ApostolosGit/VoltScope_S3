#include "async_archive.h"
#include <cassert>
#include <cstdio>
#include <vector>
using namespace pq;
struct MemorySink:ArchiveSink{
 std::vector<uint8_t> bytes;bool committed=false,fail=false;
 bool open(size_t)override{bytes.clear();committed=false;return true;}
 bool write(const void* p,size_t n)override{if(fail)return false;const auto* b=static_cast<const uint8_t*>(p);bytes.insert(bytes.end(),b,b+n);return true;}
 void flush()override{}
 bool close(bool ok)override{committed=ok;return ok;}
};
static MemorySink sink;static AsyncWriter writer(sink);static MultiArchive a(writer);static Engine e;static LongHistory h;
static void pump(){while(writer.consume()){};}
static void start(){static Frame frames[8];h.bind(frames,8);e.longHistory=&h;e.reset();a.reset();a.enabled=true;h.push({12,-34});h.freeze();e.triggerAt=1;e.n=2;a.start(e,1234567,true);assert(a.active);pump();}
static void fixture(const char* path){FILE* f=fopen(path,"wb");assert(f);assert(fwrite(sink.bytes.data(),1,sink.bytes.size(),f)==sink.bytes.size());fclose(f);}
int main(){
 Crc32 c;c.update("1234",4);c.update("56789",5);assert(c.value()==0xcbf43926u);
 for(int k=0;k<2;k++){
  start();for(unsigned i=0;i<130;++i)assert(a.add({REC_RMS,0,0,0,i+2,0,0}));
  a.finish(e,COMPLETE);pump();assert(sink.committed&&!writer.busy.load());
  ArchiveHeader head;ArchiveRecord tail;memcpy(&head,sink.bytes.data(),sizeof head);memcpy(&tail,sink.bytes.data()+sink.bytes.size()-sizeof tail,sizeof tail);
  assert(memcmp(head.magic,"PQE07LE",8)==0&&head.flags==(CRC_FLAG|1u)&&head.origin==1234567&&tail.type==REC_END);
  c.reset();c.update(sink.bytes.data(),sink.bytes.size()-4);assert(c.value()==tail.value);
  if(k==0)fixture("fixture.pqe");
 }
 start();a.abort();pump();assert(!sink.committed&&!writer.busy.load());
 start();sink.fail=true;a.add({REC_RMS,0,0,0,2,0,0});a.finish(e,COMPLETE);pump();assert(!sink.committed);sink.fail=false;
 start();ArchiveRecord bad[2]={{REC_END,0,0,COMPLETE,2,0,0},{REC_RMS,0,0,0,3,0,0}};assert(writer.data(bad,2));assert(writer.end(true,COMPLETE));pump();assert(!sink.committed);
 puts("PASS CRC reference, two transactions, block boundaries, no-footer abort, failed write and invalid footer order");
}
