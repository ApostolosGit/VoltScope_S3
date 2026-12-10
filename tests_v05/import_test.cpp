#include "importer.h"
#include <cassert>
#include <cstdio>
#include <cstring>
int main(){static pq::Engine e;pq::Importer imp(e);
 assert(imp.row("0,0,0")); imp.begin();
 assert(imp.row("-1,0,0"));assert(imp.row("0,nan,0"));assert(imp.row("0,inf,0"));assert(imp.row("0,4000,0"));assert(imp.row("0,1,2,3"));assert(e.n==0);
 assert(!imp.row("12345,1.25,-2.5"));assert(e.n==1&&e.history[0].a==13&&e.history[0].b==-25);
 assert(imp.row("12345,0,0"));assert(imp.row("12545,0,0"));assert(e.n==1);assert(!imp.row("12445,0,0"));assert(e.n==2);imp.finish();assert(imp.row("12545,0,0"));
 puts("PASS CSV syntax, finite range, timestamps, rejection without mutation");
 for(size_t k=0;k<2;++k){imp.begin();uint32_t gap=k?200:100;char line[100];
  for(uint32_t i=0;i<6000;++i){double base=230*sqrt(2.0)*sin(6.283185307179586*i/200.0);double a=(i>=2000+25&&i<2025+gap)?0:base;double b=(i>=2025+gap+25&&i<4025+gap+25)?0:base;snprintf(line,sizeof line,"%llu,%.1f,%.1f",(unsigned long long)100*i,a,b);assert(!imp.row(line));}
  imp.finish();bool a=false,b=false;for(uint32_t i=0;i<e.ne;++i){auto ev=e.events[i];if(ev.kind!=pq::GAP)continue;if(ev.ch==1){a=true;assert(abs(int(ev.end-ev.start)-int(gap))<=10);}else{b=true;assert(abs(int(ev.end-ev.start)-2000)<=10);}}
  assert(a&&b&&e.traceN==pq::PRE+pq::POST&&!e.dropped);printf("PASS CSV replay: %u ms CH1, 200 ms CH2, %u frames, %u events\n",gap/10,e.n,e.ne);
 }
 imp.begin();for(int i=0;i<200;++i){char row[64];snprintf(row,sizeof row,"%d,0,0",i*100);assert(!imp.row(row));}imp.finish();assert(e.c[0].gapQualified&&e.c[1].gapQualified&&e.ne==0);puts("PASS unfinished gaps retained as open, not falsely closed");
}
