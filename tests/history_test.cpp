#include "importer.h"
#include <cassert>
#include <cstdio>
#include <vector>
int main(){
 using namespace pq;
 static_assert(LONG_CAP==1200000,"120 seconds");
 std::vector<Frame> buf(LONG_CAP);
 LongHistory h;h.bind(buf.data(),LONG_CAP);
 for(uint32_t i=0;i<LONG_CAP+12345;++i)h.push({int16_t(i%30000),int16_t(-int(i%30000))});
 assert(h.count==LONG_CAP&&h.first()==12345&&h.next==LONG_CAP+12345);
 Frame f;
 for(uint32_t i=0;i<h.count;++i){assert(h.get(i,f));assert(f.a==int((h.first()+i)%30000)&&f.b==-int((h.first()+i)%30000));}
 assert(!h.get(h.count,f));puts("PASS full capacity, wrap and all 1,200,000 ordered pairs");
 h.freeze();h.push({7,8});assert(h.next==LONG_CAP+12345);h.clear();assert(!h.frozen&&!h.count&&!h.next);puts("PASS freeze and clear");
 static Engine e;e.longHistory=&h;
 run(e,EXTRA_CASES[1]);assert(!h.frozen&&h.count==LONG_CAP&&h.first()==50000&&h.next==1250000&&!e.triggered);puts("PASS 125 s normal, last 120 s retained");
 run(e,EXTRA_CASES[0]);assert(e.triggered&&h.frozen&&h.count==LONG_CAP&&h.next==e.triggerAt&&h.first()==h.next-LONG_CAP&&e.n>h.next);assert(e.traceN==PRE+POST);
 uint32_t first=h.first(),next=h.next;assert(h.get(0,f));Frame firstFrame=f;assert(h.get(h.count-1,f));Frame lastFrame=f;
 for(uint32_t i=0;i<1000;++i){e.feed({0,0});}
 assert(h.first()==first&&h.next==next&&h.get(0,f)&&f.a==firstFrame.a&&f.b==firstFrame.b);assert(h.get(h.count-1,f)&&f.a==lastFrame.a&&f.b==lastFrame.b);
 printf("PASS 125 s pretrigger, frozen indices %u..%u exclusive; post analysis continued\n",first,next);
 Importer imp(e);imp.begin();assert(h.count==0&&!h.frozen&&e.longHistory==&h);assert(!imp.row("12345,1.5,-1.5"));assert(imp.row("12545,0,0"));assert(h.count==1&&h.get(0,f)&&f.a==15&&f.b==-15);assert(!imp.row("12445,2,-2"));assert(h.count==2);imp.finish();puts("PASS replay reset, timestamp rejection leaves history unchanged");
 h.bind(nullptr,LONG_CAP);run(e,CASES[1]);assert(!h.capacity&&!h.count&&e.triggered&&e.ne>0);puts("PASS unavailable PSRAM leaves V0.2 analysis operational");
}
