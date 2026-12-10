#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
namespace pq {
// Independent 2048-byte blocks. Token 0..127: literal length token+1.
// Token 128..255: match length (token&127)+3, then LE16 backward distance.
// No cross-block state. Incompressible blocks are stored raw.
constexpr size_t ZIP_BLOCK=2048;
inline size_t packBlock(const uint8_t* in,size_t n,uint8_t* out,size_t cap){
 if(!n||n>ZIP_BLOCK)return 0;
 int16_t table[1024];for(auto& x:table)x=-1;
 size_t i=0,o=0,lit=0;
 auto hash=[&](size_t p){return (unsigned(in[p])*251u+unsigned(in[p+1])*31u+in[p+2])&1023u;};
 auto literals=[&](size_t end){
  while(lit<end){size_t k=end-lit;if(k>128)k=128;if(o+1+k>cap)return false;out[o++]=uint8_t(k-1);memcpy(out+o,in+lit,k);o+=k;lit+=k;}return true;
 };
 while(i+2<n){
  unsigned h=hash(i);int prev=table[h];table[h]=int16_t(i);
  size_t k=0;
  if(prev>=0){size_t p=size_t(prev);while(k<130&&i+k<n&&in[p+k]==in[i+k])++k;}
  if(k>=4){
   if(!literals(i)||o+3>cap)return 0;
   unsigned dist=unsigned(i-size_t(prev));out[o++]=uint8_t(128+k-3);out[o++]=uint8_t(dist);out[o++]=uint8_t(dist>>8);
   size_t end=i+k;for(size_t j=i+1;j<end&&j+2<n;++j)table[hash(j)]=int16_t(j);
   i=end;lit=i;
  }else ++i;
 }
 if(!literals(n))return 0;
 return o<n?o:0;
}
inline bool unpackBlock(const uint8_t* in,size_t n,uint8_t* out,size_t expected){
 size_t i=0,o=0;
 if(!expected||expected>ZIP_BLOCK)return false;
 while(i<n){unsigned t=in[i++];size_t k=(t&127)+(t<128?1:3);
  if(k>expected-o)return false;
  if(t<128){if(k>n-i)return false;memcpy(out+o,in+i,k);i+=k;o+=k;}
  else{if(n-i<2)return false;size_t d=in[i]|(unsigned(in[i+1])<<8);i+=2;if(!d||d>o)return false;while(k--){out[o]=out[o-d];++o;}}
 }
 return o==expected;
}
}
