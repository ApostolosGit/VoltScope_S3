#pragma once
#include <Arduino.h>
#include <LittleFS.h>
#include "archive.h"
namespace pq {
struct FlashSink : ArchiveSink {
 bool mounted=false; File file; unsigned id=0; char path[32]{}; uint32_t writes=0;
 static void filename(char* out,unsigned n,bool partial){snprintf(out,32,"/e%04u.%s",n,partial?"part":"pqe");}
 bool mount(){mounted=LittleFS.begin(false);return mounted;}
 size_t freeBytes(){if(!mounted)return 0;size_t t=LittleFS.totalBytes(),u=LittleFS.usedBytes();return u<t?t-u:0;}
 bool open(size_t minimum) override {
  if(!mounted||freeBytes()<minimum)return false;
  // Never overwrite an old or interrupted archive.
  char done[32];for(id=1;id<=9999;++id){filename(path,id,true);filename(done,id,false);if(!LittleFS.exists(path)&&!LittleFS.exists(done))break;}
  if(id>9999)return false;
  file=LittleFS.open(path,FILE_WRITE);writes=0;return bool(file);
 }
 bool write(const void* ptr,size_t n) override {
  if(!file)return false;
  size_t written=file.write(static_cast<const uint8_t*>(ptr),n);
  if(++writes%32==0)delay(1);
  return written==n && file.getWriteError()==0;
 }
 void flush() override {if(file)file.flush();}
 bool close(bool valid) override {
  if(file){file.flush();if(file.getWriteError())valid=false;file.close();}
  if(!valid)return false;
  char done[32];filename(done,id,false);return LittleFS.rename(path,done);
 }
 bool find(unsigned n,char* out){if(!mounted||n==0||n>9999)return false;filename(out,n,false);if(LittleFS.exists(out))return true;filename(out,n,true);return LittleFS.exists(out);}
};
}
