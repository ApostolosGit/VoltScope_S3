#include "engine.h"
#include <cstdio>
#include <cassert>
int main(){static pq::Engine e;
 for(size_t i=0;i<pq::CASE_COUNT;++i){auto& s=pq::CASES[i];pq::run(e,s);printf("%s: %u records\n",s.label,e.ne);bool gap1=false,gap2=false,sag=false,swell=false;
 for(uint32_t j=0;j<e.ne;++j){auto a=e.events[j];printf("  CH%u %s start=%.1f ms duration=%.1f ms\n",a.ch,pq::name(a.kind),a.start/10.,(a.end-a.start)/10.); if(a.ch==1&&a.kind==pq::GAP){gap1=true;if(i==1||i==2)assert(fabs((a.end-a.start)/10.-(i==1?10:20))<=1.0);}if(a.ch==2&&a.kind==pq::GAP){gap2=true;assert(fabs((a.end-a.start)/10.-180000)<=1.0);} if(a.ch==1&&a.kind==pq::SAG)sag=true;if(a.ch==1&&a.kind==pq::SWELL)swell=true;}
 assert(!e.dropped);if(i==0){assert(e.ne==0&&!e.triggered);}else{assert(gap2&&e.traceN==pq::PRE+pq::POST);if(i==1||i==2)assert(gap1);if(i==3)assert(sag);if(i==4)assert(swell);if(i==5)assert(!gap1&&!sag&&!swell);}
 }
 puts("ALL SIX TESTS PASSED");
}
