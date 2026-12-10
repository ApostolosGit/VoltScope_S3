// Extract the classifier from the actual sketch using run_classifier.py.
#include <cstdint>
#include <cassert>
#include <cstdio>
enum Kind : uint8_t { GAP=1,SAG=2,SWELL=3,RMS_LOSS=4 };
#include "classifier.inc"
int main(){
 assert(classifyRms(0,23)==SAG && classifyRms(0,150)==0 && classifyRms(0,270)==0);
 assert(classifyRms(0,22.9f)==RMS_LOSS && classifyRms(0,149.9f)==SAG && classifyRms(0,270.1f)==SWELL);
 assert(classifyRms(RMS_LOSS,24.9f)==RMS_LOSS && classifyRms(RMS_LOSS,25)==SAG);
 assert(classifyRms(SAG,154.9f)==SAG && classifyRms(SAG,155)==0);
 assert(classifyRms(SWELL,265.1f)==SWELL && classifyRms(SWELL,265)==0);
 assert(classifyRms(SAG,0)==RMS_LOSS && classifyRms(SWELL,0)==RMS_LOSS && classifyRms(RMS_LOSS,280)==SWELL && classifyRms(SWELL,140)==SAG && classifyRms(SAG,280)==SWELL);
 uint8_t a=0,b=0,c=0;unsigned na=0,nb=0,nc=0;
 for(int i=0;i<1000;++i){auto x=classifyRms(a,i%2?151:149),y=classifyRms(b,i%2?269:271),z=classifyRms(c,i%2?24:22);na+=x!=a;nb+=y!=b;nc+=z!=c;a=x;b=y;c=z;}
 assert(na==1&&nb==1&&nc==1&&a==SAG&&b==SWELL&&c==RMS_LOSS);
 assert(classifyRms(a,155)==0&&classifyRms(b,265)==0&&classifyRms(c,230)==0);
 puts("PASS entry boundaries; exit boundaries; direct transitions; 1000 alternating values per state; recovery");
}
