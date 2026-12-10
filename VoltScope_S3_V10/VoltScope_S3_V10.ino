#include <Arduino.h>
#include "engine.h"
#include "importer.h"
#include "flash_sink.h"
#include "packed_sink.h"
#include "validation.h"
#include "async_archive.h"
#include "web_ui.h"
#include "clock_service.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <string.h>
#include <stdlib.h>
#include <esp_heap_caps.h>
#include <stdio.h>
#include <esp_system.h>
#include <esp_timer.h>

static pq::LongHistory longHistory;
static pq::Engine engine;
static pq::Importer input(engine);
static bool imported=false;
static pq::FlashSink disk;
static pq::PackedSink packedDisk(disk);
static pq::AsyncWriter writer(packedDisk);
static pq::MultiArchive archive(writer);
static TaskHandle_t writerTask=nullptr;
static pq::Settings settings;
static Preferences prefs;
static bool prefsReady=false,webReady=false,running=false,demoPending=false;
static WebServer web(80);
static pq::ClockService clockService;
static pq::ClockStamp archiveClock(){return clockService.stamp();}
static pq::Frame* historyMemory=nullptr;
static uint32_t rejectedRows=0,writerTimeouts=0;
static int bootPartials=-1;
static esp_reset_reason_t resetReason=ESP_RST_UNKNOWN;
static const char* resetLabel(){
 switch(resetReason){
 case ESP_RST_POWERON:return "POWER_ON";case ESP_RST_EXT:return "EXTERNAL";
 case ESP_RST_SW:return "SOFTWARE";case ESP_RST_PANIC:return "PANIC";
 case ESP_RST_INT_WDT:return "INT_WATCHDOG";case ESP_RST_TASK_WDT:return "TASK_WATCHDOG";
 case ESP_RST_WDT:return "WATCHDOG";case ESP_RST_DEEPSLEEP:return "DEEP_SLEEP";
 case ESP_RST_BROWNOUT:return "BROWNOUT";default:return "UNKNOWN_OR_OTHER";
 }
}
static String diagnosticsJson();
static int countPartials();
static bool webBusy(){return running||demoPending||input.active||archive.active||writer.busy.load();}
static bool resizeHistory(uint32_t seconds){
 size_t bytes=size_t(seconds)*pq::FS*sizeof(pq::Frame);
 auto* p=static_cast<pq::Frame*>(heap_caps_realloc(historyMemory,bytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
 if(!p)return false;
 historyMemory=p;longHistory.bind(p,seconds*pq::FS);engine.longHistory=&longHistory;return true;
}
static void webPoll(){clockService.poll();if(webReady)web.handleClient();}

static void writeTask(void*){for(;;){if(!writer.consume())delay(1);}}
static void recordFrame(const pq::Engine&,pq::Frame f){archive.frame(engine,f,imported?input.origin:0,imported);}
static void recordEvent(const pq::Event& e){archive.event(e);}
// Offline replay/simulation can slow down without altering the recorded sample timestamps.
// This wait is OUTSIDE the analysis observer and is not a real-time acquisition design.
static bool waitWriter(bool all){uint32_t t=millis();while(all?writer.busy.load():(writer.held.load()||writer.pending()>=20)){
 if(millis()-t>120000u){++writerTimeouts;return false;}delay(1);
 }return true;}
static void archiveStatus(){bool busy=writer.busy.load();Serial.printf("# ARCHIVE enabled=%u mounted=%u active=%u busy=%u groups=%lu committed=%lu errors=%lu missed=%lu overflows=%lu pending=%u highwater=%lu history_skipped=%lu rearms=%lu reason=%u id=%u free=%lu\n",unsigned(archive.enabled),unsigned(disk.mounted),unsigned(archive.active),unsigned(busy),(unsigned long)archive.groups,(unsigned long)writer.committed.load(),(unsigned long)writer.errors.load(),(unsigned long)archive.missed,(unsigned long)archive.overflows,writer.pending(),(unsigned long)writer.highWater.load(),(unsigned long)archive.historySkipped,(unsigned long)archive.rearms,unsigned(writer.lastReason.load()),busy?0:disk.id,(unsigned long)(busy?0:disk.freeBytes()));}
static void listArchives(){
 if(writer.busy.load()){Serial.println("ERR writer_busy");return;}
 if(!disk.mounted){Serial.println("ERR flash_not_mounted");return;}
 File root=LittleFS.open("/");if(!root){Serial.println("ERR list_failed");return;}
 for(File f=root.openNextFile();f;f=root.openNextFile()){if(!f.isDirectory())Serial.printf("%s,%lu\n",f.name(),(unsigned long)f.size());f.close();}
 root.close();Serial.println("# END_FILES");
}
static void download(unsigned id,unsigned long off,unsigned long count){
 if(writer.busy.load()){Serial.println("ERR writer_busy");return;}
 char path[32];if(count==0||count>2048||!disk.find(id,path)){Serial.println("ERR download_range_or_file");return;}
 File f=LittleFS.open(path,FILE_READ);if(!f||off>f.size()||count>f.size()-off||!f.seek(off)){Serial.println("ERR download_range");return;}
 uint8_t bytes[2048];if(f.read(bytes,count)!=count){Serial.println("ERR download_read");return;}
 f.close();Serial.printf("DATA %lu %lu\n",off,count);Serial.write(bytes,count);Serial.println();
}
static void finishArchive(uint8_t reason){archive.finish(engine,reason);}
static bool endSession(uint8_t reason){finishArchive(reason);input.finish();if(!waitWriter(true)){Serial.println("ERR writer_timeout");return false;}return true;}

static char line[128];
static size_t used=0;
static bool overflow=false;
static void cooperate(){static uint32_t ticks=0;if(!waitWriter(false)){archive.abort();}if(++ticks%64==0){webPoll();delay(1);}}
static void menu(){
  Serial.println("\nVoltScope S3 v1.0-rc1 -- SYNTHETIC / RECORDED DATA REPLAY");
  Serial.println("0=normal 1=10ms 2=20ms 3=sag 4=swell 5=TELE only");
  Serial.println("6=125s then 10ms gap, 7=125s normal (wrap test)");
  Serial.println("p=PSRAM history status, w=last 1000 stored rows, w OFFSET COUNT=chunk (max 10000)");
  Serial.println("i=begin CSV import, x=finish, q=abort, s=status");
  Serial.println("c=waveform CSV, e=events CSV, h=help (newline required)");
  Serial.println("a on/a off=enable/disable archive for NEXT session; f=flash status; l=list files");
  Serial.println("k=clock status (processing UTC, not source event time)");
  Serial.println("j=diagnostics JSON (read-only)");
  Serial.println("v=isolated synthetic self-test, no archive writes (idle only)");
  Serial.println("8=configured demo; 9=repeated outage during recovery");
  Serial.println("t=two independent groups; check free space first");
  Serial.println("d ID OFFSET COUNT=download binary chunk (max 2048), m FORMAT=erase event filesystem");
  Serial.println("CSV: time_us,ch1_V,ch2_V (100 us grid, signed centered values)");
}
static void printStatus(){
  Serial.printf("# mode=%s active=%u frames=%lu events=%lu dropped=%lu origin_us=%llu\n",
    imported?"REPLAY":"SIMULATION",unsigned(input.active),(unsigned long)engine.n,(unsigned long)engine.ne,(unsigned long)engine.dropped,
    (unsigned long long)(imported?input.origin:0));
}
static void printHistoryStatus(){
  Serial.printf("# HISTORY capacity=%lu count=%lu first=%lu next=%lu frozen=%u bytes=%lu origin_us=%llu\n",
    (unsigned long)longHistory.capacity,(unsigned long)longHistory.count,
    (unsigned long)longHistory.first(),(unsigned long)longHistory.next,
    unsigned(longHistory.frozen),(unsigned long)longHistory.capacity*sizeof(pq::Frame),
    (unsigned long long)(imported?input.origin:0));
}
static void printHistory(uint32_t offset,uint32_t count){
  if(input.active){Serial.println("ERR finish_import_first");return;}
  if(!longHistory.capacity){Serial.println("ERR psram_unavailable");return;}
  if(offset>longHistory.count||count>10000||count>longHistory.count-offset){Serial.println("ERR history_range");return;}
  printHistoryStatus();
  Serial.println("time_us,ch1_V,ch2_V");
  for(uint32_t i=0;i<count;++i){
    pq::Frame f;
    if(!longHistory.get(offset+i,f)){Serial.println("ERR history_read");return;}
    uint64_t t=(imported?input.origin:0)+uint64_t(longHistory.first()+offset+i)*pq::DT_US;
    Serial.printf("%llu,%.1f,%.1f\n",(unsigned long long)t,f.a/10.0,f.b/10.0);
    if(i%128==0)delay(1);
  }
  Serial.println("# END_HISTORY");
}
static void printEvent(unsigned ch,uint8_t kind,uint32_t start,uint32_t end,float extreme,bool open){
  Serial.printf("%u,%s,%s,%llu,%llu,%llu,",ch,pq::name(kind),open?"OPEN":"CLOSED",
    (unsigned long long)start*pq::DT_US,(unsigned long long)end*pq::DT_US,(unsigned long long)(end-start)*pq::DT_US);
  if(kind!=pq::GAP)Serial.printf("%.2f",extreme);Serial.println();
}
static void printEvents(){
  printStatus();
  Serial.println("channel,type,status,start_rel_us,end_or_last_rel_us,duration_or_min_us,extreme_rms_V");
  for(uint32_t i=0;i<engine.ne;++i){const auto& a=engine.events[i];printEvent(a.ch,a.kind,a.start,a.end,a.extreme,false);}
  // An unfinished anomaly is not a measured recovery. Report lower bound only.
  for(unsigned i=0;i<2;++i){const auto& a=engine.c[i];
    if(a.gapQualified)printEvent(i+1,pq::GAP,a.gapStart,engine.n,0,true);
    if(a.state)printEvent(i+1,a.state,a.rmsStart,engine.n-engine.n%pq::STEP,a.extreme,true);
  }
  Serial.println("# END_EVENTS");
}
static void printTrace(){
  if(!engine.traceN){Serial.println("# no anomaly trace");Serial.println("# END_TRACE");return;}
  Serial.printf("# trigger_rel_us=%llu\n",(unsigned long long)engine.triggerAt*pq::DT_US);
  Serial.println("relative_us,ch1_V,ch2_V");
  for(uint32_t i=0;i<engine.traceN;++i){const auto& f=engine.trace[i];
    int64_t t=(int64_t(engine.traceFirst)+i-engine.triggerAt)*pq::DT_US;
    Serial.printf("%lld,%.1f,%.1f\n",(long long)t,f.a/10.0,f.b/10.0);
    if(i%128==0)delay(1);
  }
  Serial.println("# END_TRACE");
}
static void execute(int s){
  if(!endSession(pq::ABORTED))return;archive.reset(); imported=false;running=true;
  const uint32_t first=(settings.pre+1)*pq::FS+25;
  const uint32_t b0=first+125,b1=b0+settings.duration*pq::FS;
  const uint32_t quiet=settings.post*pq::FS;
  const pq::Scenario longCases[]={
   {"CONFIGURED_ARCHIVE",first,first+100,b0,b1,0,b1+quiet+2*pq::FS},
   {"REPEATED_DURING_RECOVERY",first,first+100,first+quiet/2,first+quiet/2+2000,0,first+quiet/2+2000+quiet+2*pq::FS}
  };
  const auto& scenario=s<6?pq::CASES[s]:s<8?pq::EXTRA_CASES[s-6]:longCases[s-8];
  Serial.printf("# SIMULATION %s (virtual time)\n",scenario.label);
  pq::run(engine,scenario,cooperate);endSession(pq::INPUT_END);printEvents();printHistoryStatus();archiveStatus();running=false;
}
static void twoGroups(){
 if(!endSession(pq::ABORTED))return;archive.reset();engine.reset();imported=false;running=true;
 // 125 s initial normal history; two separate brief anomalies, each followed by >120 s quiet.
 // Extra margin allows the second group to acquire a complete history after snapshot release.
 constexpr uint32_t first=1250025, second=2500025,total=3751000;
 int16_t normal[pq::WIN];for(unsigned i=0;i<pq::WIN;++i)normal[i]=lround(2300*sqrt(2.0)*sin(6.283185307179586*i/pq::WIN));
 Serial.println("# SIMULATION TWO_INDEPENDENT_GROUPS (virtual time)");
 for(uint32_t i=0;i<total;++i){int16_t v=normal[i%pq::WIN];
  bool a=(i>=first&&i<first+100)||(i>=second&&i<second+200);
  bool b=(i>=first+125&&i<first+2125)||(i>=second+225&&i<second+2225);
  engine.feed({a?int16_t(0):v,b?int16_t(0):v});if(i%128==0)cooperate();
  // Wait for durable close at a group boundary only for this accelerated offline test.
  if(!archive.attempted&&writer.busy.load()&&!waitWriter(true)){Serial.println("ERR writer_timeout");break;}
 }
 endSession(pq::INPUT_END);printEvents();printHistoryStatus();archiveStatus();running=false;
}
static void validationYield(){static unsigned count=0;if(++count%64==0)delay(1);}
static void selfTest(){
 if(webBusy()){Serial.println("ERR busy_self_test");return;}
 int64_t start=esp_timer_get_time();
 auto r=pq::validate(validationYield);
 uint64_t elapsed=uint64_t(esp_timer_get_time()-start);
 Serial.printf("# SELFTEST pass=%u allocated=%u crc=%u codec=%u ring=%u normal=%u frames=%lu elapsed_us=%llu (CPU only, includes yields)\n",unsigned(r.pass()),unsigned(r.allocated),unsigned(r.crc),unsigned(r.codec),unsigned(r.ring),unsigned(r.normal),(unsigned long)r.frames,(unsigned long long)elapsed);
}
static void handle(const char* cmd){
  if(!*cmd)return;
  if(strcmp(cmd,"h")==0){menu();return;}
  if(strcmp(cmd,"j")==0){Serial.println(diagnosticsJson());return;}
  if(strcmp(cmd,"v")==0){selfTest();return;}
  if(strcmp(cmd,"k")==0){auto st=clockService.stamp();Serial.printf("# CLOCK utc=%lu flags=%lu last_sync=%lu ntp=%u online=%u\n",(unsigned long)st.seconds,(unsigned long)st.flags,(unsigned long)clockService.last(),unsigned(clockService.ntpRequested()),unsigned(clockService.online()));return;}
  if(strcmp(cmd,"s")==0){printStatus();printHistoryStatus();return;}
  if(strcmp(cmd,"p")==0){printHistoryStatus();return;}
  if(strcmp(cmd,"q")==0){if(endSession(pq::ABORTED))Serial.println("ABORTED partial data retained");return;}
  if(strcmp(cmd,"i")==0){if(!endSession(pq::ABORTED))return;archive.reset();input.begin();imported=true;Serial.println("READY");return;}
  if(strcmp(cmd,"x")==0){if(!input.active){Serial.println("ERR not_importing");return;}if(endSession(pq::INPUT_END))Serial.println("DONE");return;}
  if(input.active){
    if(strcmp(cmd,"time_us,ch1_V,ch2_V")==0&&engine.n==0){Serial.println("HEADER_OK");return;}
    if(!waitWriter(false)){Serial.println("ERR writer_timeout");return;}
    if(!archive.attempted&&writer.busy.load()&&!waitWriter(true)){Serial.println("ERR writer_timeout");return;}
    const char* err=input.row(cmd);
    if(err){++rejectedRows;Serial.printf("ERR %s frame=%lu\n",err,(unsigned long)engine.n);}
    else Serial.printf("OK %lu\n",(unsigned long)engine.n);
    return;
  }
  if(strcmp(cmd,"f")==0){archiveStatus();return;}
  if(strcmp(cmd,"l")==0){listArchives();return;}
  if(strcmp(cmd,"a on")==0||strcmp(cmd,"a off")==0){if(writer.busy.load()){Serial.println("ERR writer_busy");return;}if(strcmp(cmd,"a on")==0&&!writerTask){Serial.println("ERR writer_task_unavailable");return;}archive.enabled=strcmp(cmd,"a on")==0;archiveStatus();return;}
  if(strcmp(cmd,"m FORMAT")==0){
   if(archive.active||writer.busy.load()){Serial.println("ERR archive_active");return;}
   if(disk.mounted)LittleFS.end();disk.mounted=false;
   if(!LittleFS.format()){Serial.println("ERR format_failed");return;}
   disk.mount();archiveStatus();return;
  }
  if(cmd[0]=='d'&&cmd[1]==' '){unsigned id;unsigned long off,count;char extra;if(sscanf(cmd+2,"%u %lu %lu %c",&id,&off,&count,&extra)!=3){Serial.println("ERR download_syntax");return;}download(id,off,count);return;}
  if(strcmp(cmd,"c")==0){printTrace();return;}
  if(strcmp(cmd,"w")==0){uint32_t count=longHistory.count<1000?longHistory.count:1000;printHistory(longHistory.count-count,count);return;}
  if(cmd[0]=='w'&&cmd[1]==' '){unsigned long off=0,num=0;char extra;
    if(sscanf(cmd+2,"%lu %lu %c",&off,&num,&extra)!=2||off>UINT32_MAX||num>10000){Serial.println("ERR history_range");return;}
    printHistory(uint32_t(off),uint32_t(num));return;
  }
  if(strcmp(cmd,"e")==0){printEvents();return;}
  if(strcmp(cmd,"t")==0){twoGroups();return;}
  if(cmd[0]>='0'&&cmd[0]<='9'&&!cmd[1]){execute(cmd[0]-'0');return;}
  Serial.println("ERR unknown_command");
}
static String settingsJson(){return String("{\"pre\":")+settings.pre+",\"post\":"+settings.post+",\"duration\":"+settings.duration+"}";}
static void sendSettings(){web.send(200,"application/json",String("{\"settings\":")+settingsJson()+"}");}
static bool numberArg(const char* key,uint32_t& v){
 if(!web.hasArg(key))return false;String a=web.arg(key);if(!a.length()||a.length()>4)return false;
 uint32_t x=0;for(unsigned i=0;i<a.length();++i){char c=a[i];if(c<'0'||c>'9')return false;x=x*10+(c-'0');}v=x;return true;
}
static void webStatus(){
 bool busy=webBusy();String j="{\"settings\":";j+=settingsJson();j+=",\"busy\":";j+=busy?"true":"false";j+=",\"mounted\":";j+=disk.mounted?"true":"false";
 j+=",\"free\":";if(busy||!disk.mounted)j+="null";else j+=String((unsigned long)disk.freeBytes());
 j+=",\"committed\":";j+=String(writer.committed.load());j+=",\"errors\":";j+=String(writer.errors.load());j+=",\"missed\":";j+=String(archive.missed);j+=",\"overflows\":";j+=String(archive.overflows);j+="}";web.send(200,"application/json",j);
}
static bool archiveName(const String& n){
 if(n.length()!=9&&n.length()!=10)return false;
 if(n[0]!='e'||n[5]!='.')return false;
 for(int i=1;i<=4;++i)if(n[i]<'0'||n[i]>'9')return false;
 return n.substring(1,5)!="0000"&&(n.endsWith(".pqe")||n.endsWith(".part"));
}
static int countPartials(){
 if(!disk.mounted||writer.busy.load())return -1;
 File root=LittleFS.open("/");if(!root)return -1;
 int n=0;for(File f=root.openNextFile();f;f=root.openNextFile()){
  String name=f.name();if(name.startsWith("/"))name.remove(0,1);
  if(!f.isDirectory()&&archiveName(name)&&name.endsWith(".part"))++n;
  f.close();
 }root.close();return n;
}
static String diagnosticsJson(){
 String j="{\"reset\":\"";j+=resetLabel();j+="\",\"resetCode\":";j+=String(int(resetReason));
 j+=",\"uptimeSec\":";j+=String((unsigned long)(esp_timer_get_time()/1000000));
 j+=",\"heapFree\":";j+=String((unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
 j+=",\"heapMin\":";j+=String((unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
 j+=",\"psramFree\":";j+=String((unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
 j+=",\"queuePending\":";j+=String(writer.pending());j+=",\"queueHighWater\":";j+=String(writer.highWater.load());
 j+=",\"writerTimeouts\":";j+=String(writerTimeouts);
 j+=",\"rejectedRows\":";j+=String(rejectedRows);
 j+=",\"historySkipped\":";j+=String(archive.historySkipped);
 j+=",\"rearms\":";j+=String(archive.rearms);
 j+=",\"previewDropped\":";j+=String(engine.dropped);
 j+=",\"bootPartials\":";j+=String(bootPartials);
 j+=",\"partials\":";j+=String(webBusy()?-1:countPartials());
 j+=",\"writerErrors\":";j+=String(writer.errors.load());
 j+=",\"missed\":";j+=String(archive.missed);
 j+=",\"overflows\":";j+=String(archive.overflows);
 j+="}";return j;
}
static bool idleFS(){if(webBusy()){web.send(409,"text/plain","Busy: finish the session first");return false;}if(!disk.mounted){web.send(503,"text/plain","LittleFS not mounted");return false;}return true;}
static bool localPost(){if(web.header("X-VoltScope")!="1"){web.send(403,"text/plain","Use the local interface");return false;}return true;}
static String clockJson(){
 auto st=clockService.stamp();
 String j="{\"utc\":";
 j+=String((unsigned long)st.seconds);
 j+=",\"source\":";j+=String((unsigned long)pq::stampSource(st.seconds,st.flags));
 j+=",\"lastSync\":";j+=String((unsigned long)clockService.last());
 j+=",\"ntp\":";j+=clockService.ntpRequested()?"true":"false";
 j+=",\"online\":";j+=clockService.online()?"true":"false";j+="}";return j;
}
// Refuse access via the station address; the local AP remains the control plane.
template<class H> static void route(const char* path,HTTPMethod method,H handler){
 web.on(path,method,[handler](){
  if(web.client().localIP()!=WiFi.softAPIP()){web.send(403,"text/plain","AP access only");return;}
  handler();
 });
}
static void clockRoutes(){
 route("/api/clock",HTTP_GET,[]{web.send(200,"application/json",clockJson());});
 route("/api/clock/browser",HTTP_POST,[]{
  if(!localPost())return;
  if(webBusy()){web.send(409,"text/plain","Finish the session first");return;}
  String t=web.arg("utc");if(t.length()!=10){web.send(400,"text/plain","Invalid UTC");return;}
  uint64_t sec=0;for(unsigned i=0;i<t.length();++i){char c=t[i];if(c<'0'||c>'9'){web.send(400,"text/plain","Invalid UTC");return;}sec=sec*10+c-'0';}
  if(!pq::validUtc(sec)||!clockService.setBrowser(uint32_t(sec))){web.send(409,"text/plain","Stop NTP or check browser time");return;}
  web.send(200,"application/json",clockJson());
 });
 route("/api/clock/ntp",HTTP_POST,[]{
  if(!localPost())return;
  if(webBusy()){web.send(409,"text/plain","Finish the session first");return;}
  if(!clockService.connect(web.arg("ssid"),web.arg("password"))){web.send(400,"text/plain","Invalid credentials or NTP already active");return;}
  web.send(202,"application/json",clockJson());
 });
 route("/api/clock/stop",HTTP_POST,[]{
  if(!localPost())return;
  if(webBusy()){web.send(409,"text/plain","Finish the session first");return;}
  clockService.disconnect();web.send(200,"application/json",clockJson());
 });
}
static void startWeb(){
 WiFi.persistent(false);WiFi.mode(WIFI_AP);char password[17];snprintf(password,sizeof password,"VS%08lx",(unsigned long)esp_random());
 if(!WiFi.softAP("VoltScope-S3",password)){Serial.println("# Web AP failed");return;}
 Serial.print("# Wi-Fi SSID: VoltScope-S3 / password: ");Serial.println(password);Serial.print("# Web URL: http://");Serial.println(WiFi.softAPIP());
 const char* headers[]={"X-VoltScope"};web.collectHeaders(headers,1);
 route("/",HTTP_GET,[]{web.send_P(200,"text/html; charset=utf-8",PAGE);});
 route("/api/status",HTTP_GET,webStatus);
 route("/api/diagnostics",HTTP_GET,[]{web.send(200,"application/json",diagnosticsJson());});
 route("/api/settings",HTTP_POST,[]{
  if(!localPost())return;
  if(webBusy()){web.send(409,"text/plain","Busy: finish the session first");return;}
  pq::Settings next;
  if(!numberArg("pre",next.pre)||!numberArg("post",next.post)||!numberArg("duration",next.duration)||!next.valid()){web.send(400,"text/plain","Invalid settings");return;}
  if((next.pre!=settings.pre||!longHistory.capacity)&&!resizeHistory(next.pre)){web.send(507,"text/plain","PSRAM allocation failed; old settings retained");return;}
  settings=next;archive.quietFrames=settings.post*pq::FS;archive.reset();engine.reset();
  if(!prefsReady||prefs.putBytes("config",&settings,sizeof settings)!=sizeof settings){web.send(500,"text/plain","Applied in RAM but could not save to NVS; reload page");return;}
  sendSettings();
 });
 route("/api/demo",HTTP_POST,[]{
  if(!localPost())return;
  if(!idleFS())return;
  if(!writerTask||!longHistory.capacity){web.send(503,"text/plain","Writer or PSRAM unavailable");return;}
  demoPending=true;web.send(202,"application/json","{\"queued\":true}");
 });
 route("/api/files",HTTP_GET,[]{
  if(!idleFS())return;File root=LittleFS.open("/");if(!root){web.send(500,"text/plain","List failed");return;}
  String j="[";bool first=true;
  for(File f=root.openNextFile();f;f=root.openNextFile()){String n=f.name();if(n.startsWith("/"))n.remove(0,1);if(!f.isDirectory()&&archiveName(n)){if(!first)j+=",";first=false;j+="{\"name\":\"";j+=n;j+="\",\"bytes\":";j+=String((unsigned long)f.size());j+="}";}f.close();}root.close();j+="]";web.send(200,"application/json",j);
 });
 route("/api/file",HTTP_GET,[]{
  if(!idleFS())return;String n=web.arg("name");if(!archiveName(n)){web.send(400,"text/plain","Invalid filename");return;}
  File f=LittleFS.open(String("/")+n,FILE_READ);if(!f){web.send(404,"text/plain","Not found");return;}web.streamFile(f,"application/octet-stream");f.close();
 });
 clockRoutes();
 web.onNotFound([]{web.send(404,"text/plain","Not found");});web.begin();webReady=true;
}
void setup(){
  Serial.begin(115200);delay(1200);resetReason=esp_reset_reason();
  prefsReady=prefs.begin("voltscope",false);
  pq::Settings loaded;
  if(prefsReady&&prefs.getBytesLength("config")==sizeof loaded&&prefs.getBytes("config",&loaded,sizeof loaded)==sizeof loaded&&loaded.valid())settings=loaded;
  if(!resizeHistory(settings.pre))Serial.println("# WARNING: PSRAM allocation failed; basic analysis remains available.");
  archive.quietFrames=settings.post*pq::FS;
  engine.observer=recordFrame;engine.eventObserver=recordEvent;
  if(!disk.mount())Serial.println("# LittleFS not mounted; no automatic formatting. Use m FORMAT only to initialize/erase.");
  bootPartials=countPartials();Serial.println(diagnosticsJson());
  if(xTaskCreatePinnedToCore(writeTask,"archive_writer",12288,nullptr,1,&writerTask,0)!=pdPASS){writerTask=nullptr;Serial.println("# WARNING: writer task failed");}
  clockService.begin();archive.clockStamp=archiveClock;
  startWeb();menu();printHistoryStatus();archiveStatus();Serial.println("# Ready; select a scenario or import CSV.");
}
void loop(){
  webPoll();
  if(demoPending){demoPending=false;bool was=archive.enabled;archive.enabled=true;execute(8);archive.enabled=was;}
  while(Serial.available()){
    int c=Serial.read();if(c<0)break;
    if(c=='\r'||c=='\n'){
      if(overflow){Serial.println("ERR line_too_long");}
      else if(used){line[used]='\0';handle(line);}
      used=0;overflow=false;
    }else if(c==0){overflow=true;}
    else if(!overflow){if(used<sizeof(line)-1)line[used++]=char(c);else overflow=true;}
  }
  delay(1);
}
