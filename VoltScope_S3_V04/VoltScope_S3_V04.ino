#include <Arduino.h>
#include "engine.h"
#include "importer.h"
#include "flash_sink.h"
#include "async_archive.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <string.h>
#include <stdlib.h>
#include <esp_heap_caps.h>
#include <stdio.h>

static pq::LongHistory longHistory;
static pq::Engine engine;
static pq::Importer input(engine);
static bool imported=false;
static pq::FlashSink disk;
static pq::AsyncWriter writer(disk);
static pq::MultiArchive archive(writer);
static TaskHandle_t writerTask=nullptr;
static void writeTask(void*){for(;;){if(!writer.consume())delay(1);}}
static void recordFrame(const pq::Engine&,pq::Frame f){archive.frame(engine,f,imported?input.origin:0,imported);}
static void recordEvent(const pq::Event& e){archive.event(e);}
// Offline replay/simulation can slow down without altering the recorded sample timestamps.
// This wait is OUTSIDE the analysis observer and is not a real-time acquisition design.
static bool waitWriter(bool all){uint32_t t=millis();while(all?writer.busy.load():(writer.held.load()||writer.pending()>=20)){
 if(millis()-t>120000u)return false;delay(1);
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
static void cooperate(){static uint32_t ticks=0;if(!waitWriter(false)){archive.abort();}if(++ticks%64==0)delay(1);}
static void menu(){
  Serial.println("\nVoltScope S3 v0.4 -- SYNTHETIC / RECORDED DATA REPLAY");
  Serial.println("0=normal 1=10ms 2=20ms 3=sag 4=swell 5=TELE only");
  Serial.println("6=125s then 10ms gap, 7=125s normal (wrap test)");
  Serial.println("p=PSRAM history status, w=last 1000 stored rows, w OFFSET COUNT=chunk (max 10000)");
  Serial.println("i=begin CSV import, x=finish, q=abort, s=status");
  Serial.println("c=waveform CSV, e=events CSV, h=help (newline required)");
  Serial.println("a on/a off=enable/disable archive for NEXT session; f=flash status; l=list files");
  Serial.println("8=125s pre + 180s outage + 120s recovery; 9=repeated outage during recovery");
  Serial.println("t=two independent groups (requires ~11MB free with archive enabled)");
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
  if(!endSession(pq::ABORTED))return;archive.reset(); imported=false;
  static const pq::Scenario longCases[]={
   {"FULL_ARCHIVE",1250025,1250125,1250150,3050150,0,4260000},
   {"REPEATED_DURING_RECOVERY",1250025,1250125,1500000,1502000,0,2710000}
  };
  const auto& scenario=s<6?pq::CASES[s]:s<8?pq::EXTRA_CASES[s-6]:longCases[s-8];
  Serial.printf("# SIMULATION %s (virtual time)\n",scenario.label);
  pq::run(engine,scenario,cooperate);endSession(pq::INPUT_END);printEvents();printHistoryStatus();archiveStatus();
}
static void twoGroups(){
 if(!endSession(pq::ABORTED))return;archive.reset();engine.reset();imported=false;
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
 endSession(pq::INPUT_END);printEvents();printHistoryStatus();archiveStatus();
}
static void handle(const char* cmd){
  if(!*cmd)return;
  if(strcmp(cmd,"h")==0){menu();return;}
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
    if(err)Serial.printf("ERR %s frame=%lu\n",err,(unsigned long)engine.n);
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
void setup(){
  Serial.begin(115200);delay(1200);
  const size_t bytes=size_t(pq::LONG_CAP)*sizeof(pq::Frame);
  auto* ptr=static_cast<pq::Frame*>(heap_caps_malloc(bytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
  if(ptr){longHistory.bind(ptr,pq::LONG_CAP);engine.longHistory=&longHistory;}
  else Serial.println("# WARNING: 120s PSRAM allocation failed; v0.2 analysis remains available. Check PSRAM setting.");
  engine.observer=recordFrame;engine.eventObserver=recordEvent;
  if(!disk.mount())Serial.println("# LittleFS not mounted; no automatic formatting. Use m FORMAT only to initialize/erase.");
  if(xTaskCreatePinnedToCore(writeTask,"archive_writer",6144,nullptr,1,&writerTask,0)!=pdPASS){writerTask=nullptr;Serial.println("# WARNING: writer task failed");}
  menu();printHistoryStatus();archiveStatus();Serial.println("# Ready; select a scenario or import CSV.");
}
void loop(){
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
