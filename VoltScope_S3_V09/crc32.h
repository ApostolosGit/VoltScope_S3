#pragma once
#include <stdint.h>
#include <stddef.h>
namespace pq {
// CRC-32/ISO-HDLC (reflected polynomial 0xEDB88320).
struct Crc32 {
 uint32_t state=0xffffffffu;
 void reset(){state=0xffffffffu;}
 void update(const void* ptr,size_t n){
  const auto* p=static_cast<const uint8_t*>(ptr);
  while(n--){state^=*p++;for(unsigned i=0;i<8;++i)state=(state>>1)^(0xedb88320u & (0u-(state&1u)));}
 }
 uint32_t value()const{return state^0xffffffffu;}
};
constexpr uint32_t CRC_FLAG=8u;
}
