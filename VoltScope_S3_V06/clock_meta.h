#pragma once
#include <stdint.h>
namespace pq {
// PQE04LE extension: old flags bit 0 remains replay; reserved stores processing UTC seconds.
// This is NOT a source event timestamp. Zero means no trusted clock established this boot.
enum ClockSource : uint32_t { CLOCK_UNKNOWN=0, CLOCK_BROWSER=1, CLOCK_NTP=2 };
constexpr uint32_t UTC_MIN=1577836800u, UTC_MAX=4102444799u; // 2020..2099 UTC
constexpr uint32_t CLOCK_BROWSER_FLAG=2u, CLOCK_NTP_FLAG=4u;
inline bool validUtc(uint64_t s){return s>=UTC_MIN&&s<=UTC_MAX;}
struct ClockStamp {uint32_t seconds=0,flags=0;};
inline ClockStamp makeClockStamp(uint64_t s,ClockSource source){
 if(!validUtc(s))return {};
 if(source==CLOCK_BROWSER)return {uint32_t(s),CLOCK_BROWSER_FLAG};
 if(source==CLOCK_NTP)return {uint32_t(s),CLOCK_NTP_FLAG};
 return {};
}
inline ClockSource stampSource(uint32_t seconds,uint32_t flags){
 if(!validUtc(seconds))return CLOCK_UNKNOWN;
 switch(flags&(CLOCK_BROWSER_FLAG|CLOCK_NTP_FLAG)){
 case CLOCK_BROWSER_FLAG:return CLOCK_BROWSER;case CLOCK_NTP_FLAG:return CLOCK_NTP;default:return CLOCK_UNKNOWN;}
}
}
