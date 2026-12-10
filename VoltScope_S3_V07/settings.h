#pragma once
#include <stdint.h>
namespace pq {
struct Settings {
 uint32_t pre=30, post=30, duration=300;
 bool valid() const {return pre>=5&&pre<=120&&post>=5&&post<=120&&duration>=1&&duration<=600;}
 uint64_t estimatedBytes() const {return uint64_t(pre)*40000+160000+uint64_t(post+duration)*1600+184;}
};
static_assert(sizeof(Settings)==12,"settings layout");
}
