#pragma once
#include "archive.h"
#include "block_codec.h"
namespace pq {
// Wrap existing archive bytes, including CRC, without changing analysis or inner format.
// ArchiveSink's caller owns this object; no allocation or cross-task access.
class PackedSink:public ArchiveSink{
 ArchiveSink& target;
 uint8_t raw[ZIP_BLOCK],packed[ZIP_BLOCK];size_t used=0,total=0;bool ok=false;
 bool emit(){
  if(!ok)return false;if(!used)return true;
  size_t c=packBlock(raw,used,packed,used);
  uint8_t h[4]={uint8_t(used),uint8_t(used>>8),uint8_t(c),uint8_t(c>>8)};
  ok=target.write(h,4)&&target.write(c?packed:raw,c?c:used);
  used=0;return ok;
 }
public:
 explicit PackedSink(ArchiveSink& s):target(s){}
 bool open(size_t minimum) override{
  used=total=0; // conservative reserve includes worst-case block overhead plus frequent flush boundaries
  ok=target.open(minimum+minimum/512+4096);if(!ok)return false;
  static const char magic[8]={'P','Q','Z','0','8','L','E','\0'};
  if(!target.write(magic,8)){target.close(false);ok=false;return false;}return true;
 }
 bool write(const void* ptr,size_t n) override{
  const auto* p=static_cast<const uint8_t*>(ptr);
  if(!ok||n>32u*1024u*1024u-total)return false;
  total+=n;
  while(n){size_t k=ZIP_BLOCK-used;if(k>n)k=n;memcpy(raw+used,p,k);used+=k;p+=k;n-=k;if(used==ZIP_BLOCK&&!emit())return false;}
  return true;
 }
 void flush() override{if(emit())target.flush();}
 bool close(bool valid) override{
  bool complete=emit()&&valid; // preserve buffered bytes even on abort if possible
  if(complete){const uint8_t end[4]={0,0,0,0};complete=target.write(end,4);}
  bool result=target.close(complete);ok=false;used=0;return complete&&result;
 }
};
}
