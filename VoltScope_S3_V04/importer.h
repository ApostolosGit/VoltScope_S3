#pragma once
#include "engine.h"
#include <stdlib.h>
#include <errno.h>
#include <limits.h>
#include <ctype.h>
#include <string.h>

namespace pq {
// CSV from an existing recording. Uniform time grid, centered signed values.
// This layer never controls a physical acquisition device.
struct Importer {
  Engine& e;
  uint64_t origin=0;
  bool active=false, hasOrigin=false;
  explicit Importer(Engine& engine):e(engine){}
  void begin(){e.reset();origin=0;hasOrigin=false;active=true;}
  void finish(){active=false;}
  static bool timeField(const char*& p,uint64_t& value){
    if(*p<'0'||*p>'9')return false;
    errno=0;char* q=nullptr;unsigned long long v=strtoull(p,&q,10);
    if(errno==ERANGE||q==p||*q!=',')return false;
    value=v;p=q+1;return true;
  }
  static bool signalField(const char*& p,int16_t& value,bool last){
    // Reject blank fields and non-finite/out-of-range values before rounding.
    if(!*p||isspace(static_cast<unsigned char>(*p)))return false;
    errno=0;char* q=nullptr;double v=strtod(p,&q);
    if(errno==ERANGE||q==p||!isfinite(v)||v< -3276.8||v>3276.7)return false;
    if(last?*q!='\0':*q!=',')return false;
    value=static_cast<int16_t>(lround(v*10.0));p=last?q:q+1;return true;
  }
  const char* row(const char* line){
    if(!active)return "not_importing";
    if(e.n>=UINT32_MAX-1)return "frame_limit";
    const char* p=line;uint64_t t;Frame f;
    if(!timeField(p,t)||!signalField(p,f.a,false)||!signalField(p,f.b,true))return "bad_csv";
    if(hasOrigin){uint64_t rel=uint64_t(e.n)*DT_US;
      if(origin>UINT64_MAX-rel||t!=origin+rel)return "timestamp_expected_100us_grid";
    }else{origin=t;hasOrigin=true;}
    e.feed(f);return nullptr;
  }
};
}
