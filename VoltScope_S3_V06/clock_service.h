#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <sys/time.h>
#include <time.h>
#include <esp_sntp.h>
#include <atomic>
#include "clock_meta.h"
namespace pq {
class ClockService {
 std::atomic<uint32_t> source{CLOCK_UNKNOWN};
 std::atomic<uint32_t> lastSync{0};
 std::atomic<bool> requested{false};
 bool started=false;
 static ClockService*& instance(){static ClockService* p=nullptr;return p;}
 static void synced(struct timeval* tv){
  auto* p=instance();if(!p||!p->requested.load()||!tv||tv->tv_sec<0||!validUtc(uint64_t(tv->tv_sec)))return;
  p->lastSync.store(uint32_t(tv->tv_sec));p->source.store(CLOCK_NTP);
 }
public:
 void begin(){instance()=this;}
 ClockStamp stamp()const{
  struct timeval tv{};if(gettimeofday(&tv,nullptr)!=0||tv.tv_sec<0)return {};
  return makeClockStamp(uint64_t(tv.tv_sec),ClockSource(source.load()));
 }
 uint32_t last()const{return lastSync.load();}
 bool ntpRequested()const{return requested.load();}
 bool online()const{return WiFi.status()==WL_CONNECTED;}
 bool setBrowser(uint32_t sec){
  if(requested.load()||!validUtc(sec))return false;
  struct timeval tv{};tv.tv_sec=sec;
  if(settimeofday(&tv,nullptr)!=0)return false;
  lastSync.store(sec);source.store(CLOCK_BROWSER);return true;
 }
 bool connect(const String& ssid,const String& password){
  if(requested.load()||ssid.length()==0||ssid.length()>32||password.length()>63||(password.length()>0&&password.length()<8))return false;
  // Credentials are RAM-only; no implicit network connection after power-up.
  WiFi.persistent(false);
  if(!WiFi.mode(WIFI_AP_STA))return false;
  requested.store(true);started=false;WiFi.setAutoReconnect(true);
  WiFi.begin(ssid.c_str(),password.c_str());return true;
 }
 void disconnect(){
  requested.store(false);if(started){esp_sntp_stop();started=false;}
  WiFi.setAutoReconnect(false);WiFi.disconnect(false,false);WiFi.mode(WIFI_AP);
  // Retain last successful source and time as holdover, not as fresh sync.
 }
 void poll(){
  if(!requested.load()||started||!online())return;
  sntp_set_time_sync_notification_cb(synced);
  configTime(0,0,"pool.ntp.org","time.google.com");
  started=true;
 }
};
}
