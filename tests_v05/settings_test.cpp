#include "settings.h"
#include <cassert>
#include <cstdio>
int main(){pq::Settings s;assert(s.valid()&&s.pre==30&&s.post==30&&s.duration==300);assert(s.estimatedBytes()==1888184);s.pre=4;assert(!s.valid());s.pre=120;s.post=120;s.duration=600;assert(s.valid());s.duration=601;assert(!s.valid());s.duration=1;s.post=0;assert(!s.valid());puts("PASS default settings, estimated archive size and bounds");}
