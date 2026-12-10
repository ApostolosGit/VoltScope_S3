#pragma once
#include "engine.h"
#include "block_codec.h"
#include "crc32.h"
#include <memory>
namespace pq {
struct Validation {uint32_t frames=0;bool allocated=false,crc=false,codec=false,ring=false,normal=false;bool pass()const{return allocated&&crc&&codec&&ring&&normal;}};
// Isolated synthetic CPU self-test: no existing session, filesystem or GPIO is touched.
inline Validation validate(void(*yieldFn)()=nullptr){
 Validation r;
 std::unique_ptr<Engine> e(new(std::nothrow) Engine());
 std::unique_ptr<uint8_t[]> mem(new(std::nothrow) uint8_t[3*ZIP_BLOCK]);
 if(!e||!mem)return r;
 r.allocated=true;
 Crc32 c;c.update("123456789",9);r.crc=c.value()==0xcbf43926u;
 auto* raw=mem.get();auto* z=raw+ZIP_BLOCK;auto* out=z+ZIP_BLOCK;
 for(size_t i=0;i<ZIP_BLOCK;++i)raw[i]=uint8_t(i%31);
 size_t n=packBlock(raw,ZIP_BLOCK,z,ZIP_BLOCK);r.codec=n&&unpackBlock(z,n,out,ZIP_BLOCK)&&!memcmp(raw,out,ZIP_BLOCK);
 Frame data[32];LongHistory h;h.bind(data,32);for(int i=0;i<100;++i)h.push({int16_t(i),int16_t(-i)});
 Frame f{};r.ring=h.count==32&&h.first()==68&&h.get(0,f)&&f.a==68;h.freeze();h.push({0,0});r.ring=r.ring&&h.next==100&&h.get(31,f)&&f.a==99;
 const Scenario s={"SELF_TEST",0,0,0,0,230,100000};run(*e,s,yieldFn);r.frames=e->n;r.normal=e->n==s.total&&!e->triggered&&!e->ne&&fabs(e->c[0].rms-230)<0.1&&fabs(e->c[1].rms-230)<0.1;
 return r;
}
}
