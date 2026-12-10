#include "archive.h"
#include <cassert>
#include <cstdio>
#include <vector>
using namespace pq;
struct MemorySink:ArchiveSink{
 std::vector<uint8_t> bytes;size_t limit=16000000;bool opened=false,valid=false;unsigned opens=0;
 bool open(size_t need)override{++opens;bytes.clear();valid=false;return opened=need<=limit;}
 bool write(const void* p,size_t n)override{if(!opened||n>limit-bytes.size())return false;auto* q=static_cast<const uint8_t*>(p);bytes.insert(bytes.end(),q,q+n);return true;}
 void flush()override{}
 bool close(bool ok)override{opened=false;return valid=ok;}
};
static MemorySink sink;static Archive a(sink);static Engine e;static LongHistory h;
static void observe(const Engine& x,Frame f){a.frame(x,f,123456,true);}
static ArchiveHeader header(){ArchiveHeader x;memcpy(&x,sink.bytes.data(),sizeof x);return x;}
static ArchiveRecord footer(){ArchiveRecord r;memcpy(&r,sink.bytes.data()+sink.bytes.size()-sizeof r,sizeof r);return r;}
int main(){std::vector<Frame> buf(LONG_CAP);h.bind(buf.data(),LONG_CAP);e.longHistory=&h;e.observer=observe;a.enabled=true;
 run(e,EXTRA_CASES[1]);assert(!sink.opens&&!a.active);puts("PASS no flash writes on normal stream");
 a.reset();Scenario full={"full",1250025,1250125,1250150,3050150,0,4260000};run(e,full);
 assert(a.finished&&!a.failed&&sink.valid&&a.reason==COMPLETE);auto hd=header();auto tail=footer();assert(hd.count==LONG_CAP&&hd.first+hd.count==hd.trigger&&hd.origin==123456&&hd.flags==1);assert(tail.type==REC_END&&tail.index-tail.arg==QUIET_FRAMES);assert(tail.arg>=full.b1&&tail.index<=full.total);
 size_t pos=sizeof(hd)+hd.count*sizeof(Frame);unsigned raw=0,rms=0,ev=0;for(;pos<sink.bytes.size();pos+=sizeof(ArchiveRecord)){ArchiveRecord r;memcpy(&r,sink.bytes.data()+pos,sizeof r);raw+=r.type==REC_RAW;rms+=r.type==REC_RMS;ev+=r.type==REC_EVENT;}
 assert(raw==RAW_POST&&rms>=30000&&ev>=3);printf("PASS full archive: %zu bytes, %u raw pairs, %u RMS rows, %u events, end frame %u\n",sink.bytes.size(),raw,rms,ev,tail.index);
 FILE* fp=fopen("/tmp/v04_archive_fixture.pqe","wb");assert(fp);assert(fwrite(sink.bytes.data(),1,sink.bytes.size(),fp)==sink.bytes.size());fclose(fp);
 a.reset();Scenario repeat={"repeat",1250025,1250125,1500000,1502000,0,2710000};run(e,repeat);tail=footer();assert(a.finished&&tail.arg>=repeat.b1&&tail.index-tail.arg==QUIET_FRAMES);puts("PASS repeated interruption restarts recovery timer");
 a.reset();run(e,EXTRA_CASES[0]);assert(a.active);a.finish(&e,INPUT_END);assert(a.finished&&footer().flags==INPUT_END);puts("PASS incomplete stream explicitly marked");
 a.reset();sink.limit=100;run(e,EXTRA_CASES[0]);assert(a.failed&&!a.active&&!sink.valid);puts("PASS insufficient space refuses recording");
 // Small fake sink which fails after start even though reservation was granted.
 a.reset();sink.limit=16000000;run(e,EXTRA_CASES[0]);assert(a.active);sink.limit=sink.bytes.size();for(int i=0;i<20000&&a.active;++i)e.feed({0,0});assert(a.failed&&!a.active&&!sink.valid);puts("PASS mid-stream write failure leaves partial archive");
}
