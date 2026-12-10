// VoltScope S3 V1.5-rc1 — SINGLE-FILE EDITION
// Ενοποιημένη έκδοση του commit 85a62fb.
// Μόνο συνθετικά ή ήδη καταγεγραμμένα δεδομένα CSV. Δεν χρησιμοποιεί ADC.
// Το partitions.csv παραμένει δίπλα στο .ino (δεν είναι C++ header).
// Οι αλγόριθμοι, το format PQE/PQZ και οι ρυθμίσεις 30/30/300 διατηρούνται.

// ============================================================================
// 01 | ARDUINO / ESP32 & STANDARD LIBRARIES
// ============================================================================
#include <Arduino.h>
#include <atomic>
#include <ctype.h>
#include <errno.h>
#include <esp_heap_caps.h>
#include <esp_sntp.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <limits.h>
#include <LittleFS.h>
#include <math.h>
#include <memory>
#include <new>
#include <Preferences.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>
#include <WebServer.h>
#include <WiFi.h>

// ============================================================================
// 02 | DATA MODEL, RING BUFFER & ANALYSIS
// ============================================================================
// Original module: engine.h

namespace pq {
constexpr uint32_t FS=10000, DT_US=100, WIN=200, STEP=100;
constexpr uint32_t GAP_MIN=21; // strictly greater than 2 ms
constexpr int16_t PQ_LOW_THRESHOLD=325; // 32.5 virtual volts, in decivolts
constexpr uint32_t PRE=1000, POST=2000;
struct Frame { int16_t a,b; }; // centered synthetic values, 0.1 virtual V
static_assert(sizeof(Frame)==4,"Frame must occupy four bytes");
constexpr uint32_t LONG_SECONDS=30, LONG_CAP=FS*LONG_SECONDS;
// Storage is supplied by the platform; on S3 it is allocated in PSRAM.
// This ring preserves the samples strictly before the first qualified trigger.
struct LongHistory {
  Frame* data=nullptr;
  uint32_t capacity=0, head=0, count=0, next=0;
  bool frozen=false;
  // Συνδέει τον buffer με τη δεσμευμένη μνήμη και αρχικοποιεί τους δείκτες.
  void bind(Frame* ptr,uint32_t cap){data=ptr;capacity=ptr?cap:0;clear();}
  // Μηδενίζει τους δείκτες του ring, χωρίς αποδέσμευση μνήμης.
  void clear(){head=count=next=0;frozen=false;}
  // Προσθέτει ένα ζεύγος δειγμάτων, εκτός αν το ιστορικό είναι παγωμένο.
  void push(Frame f){
    if(!capacity||frozen)return;
    data[head]=f;
    if(++head==capacity)head=0;
    if(count<capacity)++count;
    ++next;
  }
  // Παγώνει την προϊστορία ώστε να διαβάζεται χωρίς αντικατάσταση.
  void freeze(){if(capacity)frozen=true;}
  // Επιστρέφει τον απόλυτο δείκτη του παλαιότερου διαθέσιμου ζεύγους.
  uint32_t first() const {return next-count;}
  // Διαβάζει ζεύγος σε σχετική θέση μέσα στον ring.
  bool get(uint32_t offset,Frame& out) const {
    if(offset>=count||!capacity)return false;
    uint32_t oldest=(head+capacity-count)%capacity;
    out=data[(oldest+offset)%capacity];return true;
  }
};
struct Event { uint8_t ch, kind; uint32_t start,end; float extreme; };
enum Kind : uint8_t { GAP=1,SAG=2,SWELL=3,RMS_LOSS=4 };
// Υστέρηση ταξινόμησης RMS μόνο για συνθετικά / καταγεγραμμένα δεδομένα.
// Τα όρια εισόδου παραμένουν ίδια. Τα όρια εξόδου είναι επιλογή του προφίλ V1.3.
constexpr float LOSS_ENTER=23, LOSS_EXIT=25, SAG_ENTER=150, SAG_EXIT=155, SWELL_ENTER=270, SWELL_EXIT=265;
inline uint8_t classifyRms(uint8_t previous,float rms){
  if(rms<LOSS_ENTER||(previous==RMS_LOSS&&rms<LOSS_EXIT))return RMS_LOSS;
  if(rms<SAG_ENTER||(previous==SAG&&rms<SAG_EXIT))return SAG;
  if(rms>SWELL_ENTER||(previous==SWELL&&rms>SWELL_EXIT))return SWELL;
  return 0;
}
inline const char* name(uint8_t k);
// Μετατρέπει τον κωδικό συμβάντος σε αναγνώσιμο όνομα.
inline const char* name(uint8_t k) { switch(k){case GAP:return "GAP";case SAG:return "SAG";case SWELL:return "SWELL";case RMS_LOSS:return "RMS_LOSS";default:return "NORMAL";} }
struct Channel {
  int32_t ring[WIN]{}; int64_t sum=0; uint32_t pos=0, count=0;
  uint32_t gapStart=0,rmsStart=0; bool low=false, gapQualified=false;
  uint8_t state=0; float extreme=0,rms=0;
};
struct Engine {
  LongHistory* longHistory=nullptr;
  void (*observer)(const Engine&,Frame)=nullptr;
  void (*eventObserver)(const Event&)=nullptr;
  Channel c[2]{}; Event events[64]{}; uint32_t n=0, ne=0, dropped=0;
  Frame history[PRE]{}; Frame trace[PRE+POST]{};
  uint32_t traceN=0, traceFirst=0, triggerAt=0; bool triggered=false;
  // Επαναφέρει την κατάσταση του συγκεκριμένου αντικειμένου για νέα χρήση.
  void reset(){
    LongHistory* saved=longHistory; auto callback=observer; auto eventCallback=eventObserver;
    this->~Engine(); new (this) Engine();
    longHistory=saved; observer=callback; eventObserver=eventCallback;
    if(saved)saved->clear();
  }
  // Προωθεί εγγραφή ή δεδομένα προς τον επόμενο προορισμό.
  void emit(uint8_t ch,uint8_t kind,uint32_t start,uint32_t end,float extreme){
    Event ev{ch,kind,start,end,extreme};
    if(ne<64) events[ne++]=ev; else ++dropped;
    if(eventObserver)eventObserver(ev);
  }
  // Ενεργοποιεί το trigger μία φορά και διατηρεί την προϊστορία.
  void trigger(){
    if(triggered)return;
    triggered=true; triggerAt=n; traceN=0;
    if(longHistory)longHistory->freeze();
    uint32_t have=n<PRE?n:PRE; traceFirst=n-have;
    for(uint32_t i=0;i<have;++i)trace[traceN++]=history[(traceFirst+i)%PRE];
  }
  // Ενημερώνει την κατάσταση ανάλυσης ή το checksum με τα νέα δεδομένα.
  void update(Channel& x,uint8_t ch,int16_t v){
    bool islow=(v>=-PQ_LOW_THRESHOLD && v<=PQ_LOW_THRESHOLD);
    if(islow){
      if(!x.low){x.low=true;x.gapStart=n;x.gapQualified=false;}
      if(!x.gapQualified && n-x.gapStart+1>=GAP_MIN){x.gapQualified=true;trigger();}
    }else if(x.low){
      if(x.gapQualified)emit(ch,GAP,x.gapStart,n,0);
      x.low=false;x.gapQualified=false;
    }
    int32_t q=int32_t(v)*v;
    x.sum+=int64_t(q)-x.ring[x.pos]; x.ring[x.pos]=q;
    x.pos=(x.pos+1)%WIN; if(x.count<WIN)++x.count;
    if(x.count==WIN && (n+1)%STEP==0){
      x.rms=sqrt(double(x.sum)/WIN)/10.0;
      uint8_t k=classifyRms(x.state,x.rms);
      uint32_t stamp=n+1; // right edge of RMS window, exclusive
      if(k!=x.state){
        if(x.state)emit(ch,x.state,x.rmsStart,stamp,x.extreme);
        x.state=k;x.rmsStart=stamp;x.extreme=x.rms;
        if(k)trigger();
      }else if(k){
        if((k==SWELL && x.rms>x.extreme)||(k!=SWELL && x.rms<x.extreme)) x.extreme=x.rms;
      }
    }
  }
  // Επεξεργάζεται το επόμενο ζεύγος και ενημερώνει ιστορικό και observer.
  void feed(Frame f){
    update(c[0],1,f.a);update(c[1],2,f.b);
    if(triggered && n-triggerAt<POST && traceN<PRE+POST)trace[traceN++]=f;
    history[n%PRE]=f;
    if(longHistory)longHistory->push(f);
    ++n;
    if(observer)observer(*this,f);
  }
};
struct Scenario { const char* label; uint32_t a0,a1,b0,b1; float aRms; uint32_t total; };
// Times in synthetic samples; no real acquisition or GPIO operations.
constexpr Scenario CASES[]={
 {"NORMAL",0,0,0,0,230,30000},
 {"GAP_10MS",10025,10125,10150,1810150,0,1815150},
 {"GAP_20MS",10025,10225,10250,1810250,0,1815250},
 {"SAG_140V",10025,11025,10300,1810300,140,1815300},
 {"SWELL_285V",10025,11025,10300,1810300,285,1815300},
 {"TELE_ONLY",0,0,10025,1810025,230,1815025}
};
constexpr Scenario EXTRA_CASES[]={
 {"FULL_PREHISTORY_10MS",1250025,1250125,1250150,1252150,0,1255150},
 {"WRAP_NORMAL",0,0,0,0,230,1250000}
};
constexpr size_t CASE_COUNT=sizeof(CASES)/sizeof(CASES[0]);
inline void run(Engine& e,const Scenario& s,void(*yieldFn)());
// Εκτελεί συνθετικό σενάριο στον εικονικό χρόνο των δειγμάτων.
inline void run(Engine& e,const Scenario& s,void(*yieldFn)()=nullptr){
  e.reset();
  // Repeating sine table speeds up long synthetic events.
  int16_t normal[WIN], changed[WIN];
  for(uint32_t i=0;i<WIN;++i){double u=1.4142135623730951*sin(6.283185307179586*i/WIN)*10;normal[i]=lround(230*u);changed[i]=lround(s.aRms*u);}
  for(uint32_t i=0;i<s.total;++i){uint32_t p=i%WIN;
    e.feed({(i>=s.a0&&i<s.a1)?changed[p]:normal[p],(i>=s.b0&&i<s.b1)?int16_t(0):normal[p]});
    if(yieldFn && i%128==0)yieldFn();
  }
}
}

// ============================================================================
// 03 | CSV REPLAY & INPUT VALIDATION
// ============================================================================
// Original module: importer.h

namespace pq {
// CSV from an existing recording. Uniform time grid, centered signed values.
// This layer never controls a physical acquisition device.
struct Importer {
  Engine& e;
  uint64_t origin=0;
  bool active=false, hasOrigin=false;
  // Συνδέει τον CSV importer με τον πυρήνα ανάλυσης.
  explicit Importer(Engine& engine):e(engine){}
  // Αρχικοποιεί τη συγκεκριμένη συνεδρία ή υπηρεσία.
  void begin(){e.reset();origin=0;hasOrigin=false;active=true;}
  // Ολοκληρώνει τη συγκεκριμένη συνεδρία ή ομάδα με την κατάλληλη αιτία.
  void finish(){active=false;}
  // Διαβάζει και ελέγχει το πεδίο χρόνου από γραμμή CSV.
  static bool timeField(const char*& p,uint64_t& value){
    if(*p<'0'||*p>'9')return false;
    errno=0;char* q=nullptr;unsigned long long v=strtoull(p,&q,10);
    if(errno==ERANGE||q==p||*q!=',')return false;
    value=v;p=q+1;return true;
  }
  // Διαβάζει αριθμητική τιμή και απορρίπτει άκυρες ή εκτός ορίων τιμές.
  static bool signalField(const char*& p,int16_t& value,bool last){
    // Reject blank fields and non-finite/out-of-range values before rounding.
    if(!*p||isspace(static_cast<unsigned char>(*p)))return false;
    errno=0;char* q=nullptr;double v=strtod(p,&q);
    if(errno==ERANGE||q==p||!isfinite(v)||v< -3276.8||v>3276.7)return false;
    if(last?*q!='\0':*q!=',')return false;
    value=static_cast<int16_t>(lround(v*10.0));p=last?q:q+1;return true;
  }
  // Ελέγχει μία γραμμή CSV και την αποδέχεται μόνο στο σωστό χρονικό πλέγμα.
  const char* row(const char* line){
    if(!active)return "not_importing";
    if(e.n>=UINT32_MAX-1)return "frame_limit";
    const char* p=line;uint64_t t;Frame f;
    if(!timeField(p,t)||!signalField(p,f.a,false)||!signalField(p,f.b,true))return "bad_csv";
    if(hasOrigin){uint64_t rel=uint64_t(e.n)*DT_US;
      if(origin>UINT64_MAX-rel||t!=origin+rel)return "timestamp_expected_100us_grid";
    }else{origin=t;hasOrigin=true;}
    e.feed(f);return nullptr;
  }
};
}

// ============================================================================
// 04 | BINARY ARCHIVE FORMAT & LEGACY SINK
// ============================================================================
// Original module: archive.h
namespace pq {
// Portable binary format, little endian. All times are relative sample indices.
struct ArchiveHeader {char magic[8]; uint32_t fs, first, count, trigger; uint64_t origin; uint32_t flags,reserved;};
struct ArchiveRecord {uint8_t type,ch,kind,flags; uint32_t index,arg,value;};
static_assert(sizeof(ArchiveHeader)==40 && sizeof(ArchiveRecord)==16,"archive layout");
enum RecType : uint8_t {REC_RMS=1, REC_RAW=2, REC_EVENT=3, REC_END=4};
enum EndReason : uint8_t {COMPLETE=1, INPUT_END=2, ABORTED=3};
constexpr uint32_t QUIET_FRAMES=120*FS, RAW_POST=FS;
inline uint32_t packed(uint16_t a,uint16_t b);
// Συσκευάζει δύο 16-bit τιμές σε ένα πεδίο 32-bit.
inline uint32_t packed(uint16_t a,uint16_t b){return uint32_t(a)|(uint32_t(b)<<16);}
struct ArchiveSink {
 // Ανοίγει νέα εγγραφή εφόσον ικανοποιούνται οι προϋποθέσεις.
 virtual bool open(size_t minimum)=0;
 // Προωθεί bytes στον προορισμό και αναφέρει αποτυχία.
 virtual bool write(const void*,size_t)=0;
 // Προωθεί τα εκκρεμή bytes χωρίς να κλείσει την εγγραφή.
 virtual void flush()=0;
 // Κλείνει την εγγραφή· οριστικοποιεί μόνο αν είναι έγκυρη.
 virtual bool close(bool valid)=0;
 // Ορίζει τη διεπαφή και τον εικονικό καταστροφέα του προορισμού.
 virtual ~ArchiveSink()=default;
};
struct Archive {
 ArchiveSink& sink;
 bool enabled=false,active=false,attempted=false,failed=false,finished=false;
 uint32_t trigger=0,quietSince=0,eventSeen=0,records=0;
 bool quiet=false;
 uint8_t reason=0;
 ArchiveRecord block[128]{}; size_t fill=0;
 // Συνδέει τον παλιό synchronous archiver με τον προορισμό εγγραφής.
 explicit Archive(ArchiveSink& s):sink(s){}
 // Επαναφέρει την κατάσταση του συγκεκριμένου αντικειμένου για νέα χρήση.
 void reset(){if(active)finish(nullptr,ABORTED);active=attempted=failed=finished=quiet=false;trigger=quietSince=eventSeen=records=0;fill=0;reason=0;}
 // Σηματοδοτεί αποτυχία εγγραφής χωρίς επιτυχή οριστικοποίηση.
 void fail(){failed=true;if(active)sink.close(false);active=false;fill=0;}
 // Προωθεί τις συσσωρευμένες εγγραφές και ελέγχει την επιτυχία.
 bool drain(){if(!fill)return true;if(!sink.write(block,fill*sizeof(block[0]))){fail();return false;}fill=0;return true;}
 // Προσθέτει εγγραφή στο προσωρινό block.
 bool add(ArchiveRecord r){if(!active)return false;block[fill++]=r;++records;return fill<128||drain();}
 // Αρχίζει νέα ομάδα και ελέγχει την προϊστορία και τον διαθέσιμο χώρο.
 bool start(const Engine& e,uint64_t origin,bool replay){
  attempted=true;trigger=e.triggerAt;
  const LongHistory* h=e.longHistory;
  if(!h||!h->capacity||!h->frozen||h->next!=trigger){failed=true;return false;}
  // Reserve prehistory, one second raw, minimum 120 seconds summaries, and FS overhead.
  size_t need=sizeof(ArchiveHeader)+size_t(h->count)*sizeof(Frame)+size_t(RAW_POST+QUIET_FRAMES/STEP)*sizeof(ArchiveRecord)+256*1024;
  if(!sink.open(need)){failed=true;return false;}active=true;
  ArchiveHeader header={{'P','Q','E','0','4','L','E','\0'},FS,h->first(),h->count,trigger,origin,replay?1u:0u,0};
  if(!sink.write(&header,sizeof header)){fail();return false;}
  // Copy via internal RAM; no write directly from PSRAM. Yield belongs to platform sink.
  Frame temp[256];
  for(uint32_t off=0;off<h->count;){uint32_t n=h->count-off;if(n>256)n=256;
   for(uint32_t i=0;i<n;++i)if(!h->get(off+i,temp[i])){fail();return false;}
   if(!sink.write(temp,n*sizeof(Frame))){fail();return false;}off+=n;
  }
  sink.flush();return true;
 }
 // Μεταφέρει εκκρεμή συμβάντα από την προεπισκόπηση.
 void events(const Engine& e){while(active&&eventSeen<e.ne){const Event& ev=e.events[eventSeen++];
  add({REC_EVENT,ev.ch,ev.kind,0,ev.start,ev.end,uint32_t(lround(ev.extreme*10))});}}
 // Ενημερώνει την αρχειοθέτηση με το επόμενο αναλυμένο ζεύγος.
 void frame(const Engine& e,Frame f,uint64_t origin,bool replay){
  if(!enabled)return;
  if(!attempted&&e.triggered&&!start(e,origin,replay))return;
  if(!active)return;
  uint32_t i=e.n-1;
  if(i-trigger<RAW_POST)add({REC_RAW,0,0,0,i,packed(uint16_t(f.a),uint16_t(f.b)),0});
  if(active&&e.n%STEP==0){const Channel& a=e.c[0];const Channel& b=e.c[1];
   add({REC_RMS,a.state,b.state,uint8_t((a.gapQualified?1:0)|(b.gapQualified?2:0)),e.n,packed(uint16_t(lround(a.rms*10)),uint16_t(lround(b.rms*10))),0});
  }
  events(e);if(!active)return;
  const bool abnormal=e.c[0].state||e.c[1].state||e.c[0].gapQualified||e.c[1].gapQualified;
  if(abnormal)quiet=false;
  else if(!quiet){quiet=true;quietSince=e.n;}
  if(quiet&&e.n-quietSince>=QUIET_FRAMES){finish(&e,COMPLETE);return;}
  if(e.n%(5*FS)==0){if(drain())sink.flush();}
 }
 // Ολοκληρώνει τη συγκεκριμένη συνεδρία ή ομάδα με την κατάλληλη αιτία.
 void finish(const Engine* e,uint8_t why){
  if(!active)return;
  if(e){events(*e);if(!active)return;
   for(uint8_t j=0;j<2&&active;++j){const Channel& c=e->c[j];
    if(c.gapQualified)add({REC_EVENT,uint8_t(j+1),GAP,1,c.gapStart,e->n,0});
    if(c.state)add({REC_EVENT,uint8_t(j+1),c.state,1,c.rmsStart,e->n-e->n%STEP,uint32_t(lround(c.extreme*10))});
   }
  }
  if(!active)return;
  if(!add({REC_END,0,0,why,e?e->n:0,quiet?quietSince:0,e?e->dropped:0})||!drain())return;
  sink.flush();bool ok=sink.close(true);active=false;finished=ok;failed=!ok;reason=why;
 }
};
}

// ============================================================================
// 05 | CRC32 INTEGRITY
// ============================================================================
// Original module: crc32.h
namespace pq {
// CRC-32/ISO-HDLC (reflected polynomial 0xEDB88320).
struct Crc32 {
 uint32_t state=0xffffffffu;
 // Επαναφέρει την κατάσταση του συγκεκριμένου αντικειμένου για νέα χρήση.
 void reset(){state=0xffffffffu;}
 // Ενημερώνει την κατάσταση ανάλυσης ή το checksum με τα νέα δεδομένα.
 void update(const void* ptr,size_t n){
  const auto* p=static_cast<const uint8_t*>(ptr);
  while(n--){state^=*p++;for(unsigned i=0;i<8;++i)state=(state>>1)^(0xedb88320u & (0u-(state&1u)));}
 }
 // Επιστρέφει το τελικό CRC32.
 uint32_t value()const{return state^0xffffffffu;}
};
constexpr uint32_t CRC_FLAG=8u, HYSTERESIS_FLAG=16u;
}

// ============================================================================
// 06 | LOSSLESS BLOCK CODEC
// ============================================================================
// Original module: block_codec.h
namespace pq {
// Independent 2048-byte blocks. Token 0..127: literal length token+1.
// Token 128..255: match length (token&127)+3, then LE16 backward distance.
// No cross-block state. Incompressible blocks are stored raw.
constexpr size_t ZIP_BLOCK=2048;
inline size_t packBlock(const uint8_t* in,size_t n,uint8_t* out,size_t cap);
// Συμπιέζει ανεξάρτητο block· επιστρέφει 0 αν δεν υπάρχει κέρδος.
inline size_t packBlock(const uint8_t* in,size_t n,uint8_t* out,size_t cap){
 if(!n||n>ZIP_BLOCK)return 0;
 int16_t table[1024];for(auto& x:table)x=-1;
 size_t i=0,o=0,lit=0;
 // Υπολογίζει τη θέση στο μικρό hash table για τα επόμενα bytes.
 auto hash=[&](size_t p){return (unsigned(in[p])*251u+unsigned(in[p+1])*31u+in[p+2])&1023u;};
 // Εκπέμπει τα ασυμπίεστα bytes ως literal tokens.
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
inline bool unpackBlock(const uint8_t* in,size_t n,uint8_t* out,size_t expected);
// Αποσυμπιέζει block με ελέγχους ορίων και αποστάσεων.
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

// ============================================================================
// 07 | COMPRESSED ARCHIVE WRAPPER
// ============================================================================
// Original module: packed_sink.h
namespace pq {
// Wrap existing archive bytes, including CRC, without changing analysis or inner format.
// ArchiveSink's caller owns this object; no allocation or cross-task access.
// Πολιτική αποθήκευσης offline: όριο πλήθους χωρίς αυτόματη διαγραφή.
enum StorageIssue : uint32_t {STORE_OK=0,STORE_NOT_MOUNTED=1,STORE_LOW_SPACE=2,STORE_QUOTA=3,STORE_SCAN_FAILED=4,STORE_NO_ID=5,STORE_OPEN_FAILED=6,STORE_WRITE_FAILED=7,STORE_RENAME_FAILED=8,STORE_NOT_FINALIZED=9};
constexpr uint32_t STORE_MAX_QUOTA=9999;
inline size_t packedMinimum(size_t n){return n+n/512+4096;}
inline StorageIssue storageAdmission(bool mounted,size_t available,size_t minimum,uint32_t quota,int completed){
 if(!mounted)return STORE_NOT_MOUNTED;
 if(available<minimum)return STORE_LOW_SPACE;
 if(quota&&completed<0)return STORE_SCAN_FAILED;
 if(quota&&uint32_t(completed)>=quota)return STORE_QUOTA;
 return STORE_OK;
}
inline bool storedArchiveName(const char* n,bool partial){
 if(!n||strlen(n)!=(partial?10u:9u)||n[0]!='e')return false;
 bool nonzero=false;
 for(unsigned i=1;i<=4;++i){if(n[i]<'0'||n[i]>'9')return false;nonzero|=n[i]!='0';}
 return nonzero&&strcmp(n+5,partial?".part":".pqe")==0;
}

class PackedSink:public ArchiveSink{
 ArchiveSink& target;
 uint8_t raw[ZIP_BLOCK],packed[ZIP_BLOCK];size_t used=0,total=0;bool ok=false;
 // Προωθεί εγγραφή ή δεδομένα προς τον επόμενο προορισμό.
 bool emit(){
  if(!ok)return false;if(!used)return true;
  size_t c=packBlock(raw,used,packed,used);
  uint8_t h[4]={uint8_t(used),uint8_t(used>>8),uint8_t(c),uint8_t(c>>8)};
  ok=target.write(h,4)&&target.write(c?packed:raw,c?c:used);
  used=0;return ok;
 }
public:
 // Συνδέει τον συμπιεστή με το υποκείμενο μέσο αποθήκευσης.
 explicit PackedSink(ArchiveSink& s):target(s){}
 // Ανοίγει νέα εγγραφή εφόσον ικανοποιούνται οι προϋποθέσεις.
 bool open(size_t minimum) override{
  used=total=0; // conservative reserve includes worst-case block overhead plus frequent flush boundaries
  ok=target.open(packedMinimum(minimum));if(!ok)return false;
  static const char magic[8]={'P','Q','Z','0','8','L','E','\0'};
  if(!target.write(magic,8)){target.close(false);ok=false;return false;}return true;
 }
 // Προωθεί bytes στον προορισμό και αναφέρει αποτυχία.
 bool write(const void* ptr,size_t n) override{
  const auto* p=static_cast<const uint8_t*>(ptr);
  if(!ok||n>32u*1024u*1024u-total)return false;
  total+=n;
  while(n){size_t k=ZIP_BLOCK-used;if(k>n)k=n;memcpy(raw+used,p,k);used+=k;p+=k;n-=k;if(used==ZIP_BLOCK&&!emit())return false;}
  return true;
 }
 // Προωθεί τα εκκρεμή bytes χωρίς να κλείσει την εγγραφή.
 void flush() override{if(emit())target.flush();}
 // Κλείνει την εγγραφή· οριστικοποιεί μόνο αν είναι έγκυρη.
 bool close(bool valid) override{
  bool complete=emit()&&valid; // preserve buffered bytes even on abort if possible
  if(complete){const uint8_t end[4]={0,0,0,0};complete=target.write(end,4);}
  bool result=target.close(complete);ok=false;used=0;return complete&&result;
 }
};
}

// ============================================================================
// 08 | UTC METADATA
// ============================================================================
// Original module: clock_meta.h
namespace pq {
// PQE04LE extension: old flags bit 0 remains replay; reserved stores processing UTC seconds.
// This is NOT a source event timestamp. Zero means no trusted clock established this boot.
enum ClockSource : uint32_t { CLOCK_UNKNOWN=0, CLOCK_BROWSER=1, CLOCK_NTP=2 };
constexpr uint32_t UTC_MIN=1577836800u, UTC_MAX=4102444799u; // 2020..2099 UTC
constexpr uint32_t CLOCK_BROWSER_FLAG=2u, CLOCK_NTP_FLAG=4u;
inline bool validUtc(uint64_t s);
// Ελέγχει ότι ο χρόνος UTC βρίσκεται στο υποστηριζόμενο εύρος.
inline bool validUtc(uint64_t s){return s>=UTC_MIN&&s<=UTC_MAX;}
struct ClockStamp {uint32_t seconds=0,flags=0;};
inline ClockStamp makeClockStamp(uint64_t s,ClockSource source);
// Δημιουργεί χρονοσήμανση μόνο από αναγνωρισμένη πηγή ώρας.
inline ClockStamp makeClockStamp(uint64_t s,ClockSource source){
 if(!validUtc(s))return {};
 if(source==CLOCK_BROWSER)return {uint32_t(s),CLOCK_BROWSER_FLAG};
 if(source==CLOCK_NTP)return {uint32_t(s),CLOCK_NTP_FLAG};
 return {};
}
inline ClockSource stampSource(uint32_t seconds,uint32_t flags);
// Αποκωδικοποιεί την πηγή της χρονοσήμανσης από τα flags.
inline ClockSource stampSource(uint32_t seconds,uint32_t flags){
 if(!validUtc(seconds))return CLOCK_UNKNOWN;
 switch(flags&(CLOCK_BROWSER_FLAG|CLOCK_NTP_FLAG)){
 case CLOCK_BROWSER_FLAG:return CLOCK_BROWSER;case CLOCK_NTP_FLAG:return CLOCK_NTP;default:return CLOCK_UNKNOWN;}
}
}

// ============================================================================
// 09 | SYSTEM CLOCK & OPTIONAL NTP
// ============================================================================
// Original module: clock_service.h
namespace pq {
class ClockService {
 std::atomic<uint32_t> source{CLOCK_UNKNOWN};
 std::atomic<uint32_t> lastSync{0};
 std::atomic<bool> requested{false};
 bool started=false,retryWaiting=false;
 uint32_t attemptAt=0,retryAt=0;
 std::atomic<bool> attemptSynced{false};
 // Δίνει στον SNTP callback πρόσβαση στο αντικείμενο ρολογιού.
 static ClockService*& instance(){static ClockService* p=nullptr;return p;}
 // Καταγράφει επιτυχημένο συγχρονισμό SNTP.
 static void synced(struct timeval* tv){
  auto* p=instance();if(!p||!p->requested.load()||!tv||tv->tv_sec<0||!validUtc(uint64_t(tv->tv_sec)))return;
  p->lastSync.store(uint32_t(tv->tv_sec));p->source.store(CLOCK_NTP);p->attemptSynced.store(true);
 }
public:
 // Αρχικοποιεί τη συγκεκριμένη συνεδρία ή υπηρεσία.
 void begin(){instance()=this;}
 // Επιστρέφει την τρέχουσα ώρα επεξεργασίας και την πηγή της.
 ClockStamp stamp()const{
  struct timeval tv{};if(gettimeofday(&tv,nullptr)!=0||tv.tv_sec<0)return {};
  return makeClockStamp(uint64_t(tv.tv_sec),ClockSource(source.load()));
 }
 // Επιστρέφει την ώρα του τελευταίου συγχρονισμού.
 uint32_t last()const{return lastSync.load();}
 // Ελέγχει αν έχει ζητηθεί προαιρετική σύνδεση NTP.
 bool ntpRequested()const{return requested.load();}
 // Ελέγχει την κατάσταση της σύνδεσης Wi-Fi STA.
 bool online()const{return WiFi.status()==WL_CONNECTED;}
 // Επιτρέπει browser όταν δεν εκτελείται ενεργή προσπάθεια SNTP.
 bool browserAllowed()const{return !started;}
 const char* ntpState()const{
  if(!requested.load())return "OFF";
  if(!online())return "WAIT_WIFI";
  if(started)return attemptSynced.load()?"SYNCED":"WAIT_NTP";
  return retryWaiting?"RETRY":"WAIT_NTP";
 }
 // Ρυθμίζει το ρολόι από έγκυρο UTC του browser.
 bool setBrowser(uint32_t sec){
  if(!browserAllowed()||!validUtc(sec))return false;
  struct timeval tv{};tv.tv_sec=sec;
  if(settimeofday(&tv,nullptr)!=0)return false;
  lastSync.store(sec);source.store(CLOCK_BROWSER);return true;
 }
 // Ξεκινά προαιρετική σύνδεση Wi-Fi χωρίς αποθήκευση κωδικού για επανεκκίνηση.
 bool connect(const String& ssid,const String& password){
  if(requested.load()||ssid.length()==0||ssid.length()>32||password.length()>63||(password.length()>0&&password.length()<8))return false;
  // Credentials are RAM-only; no implicit network connection after power-up.
  WiFi.persistent(false);
  if(!WiFi.mode(WIFI_AP_STA))return false;
  requested.store(true);started=false;retryWaiting=false;attemptSynced.store(false);WiFi.setAutoReconnect(true);
  WiFi.begin(ssid.c_str(),password.c_str());return true;
 }
 // Τερματίζει την προαιρετική σύνδεση και διατηρεί το τοπικό AP.
 void disconnect(){
  requested.store(false);if(started){esp_sntp_stop();started=false;}retryWaiting=false;attemptSynced.store(false);
  WiFi.setAutoReconnect(false);WiFi.disconnect(false,false);WiFi.mode(WIFI_AP);
  // Retain last successful source and time as holdover, not as fresh sync.
 }
 // Ξεκινά SNTP όταν είναι διαθέσιμη η ζητηθείσα σύνδεση.
 void poll(){
  if(!requested.load())return;
  const uint32_t now=millis();
  if(!online()){
   if(started){esp_sntp_stop();started=false;}
   retryWaiting=false;attemptSynced.store(false);return;
  }
  if(started){
   // Αν δεν έρθει απάντηση, δίνουμε χρόνο για browser fallback πριν την επανάληψη.
   if(!attemptSynced.load()&&uint32_t(now-attemptAt)>=30000u){
    esp_sntp_stop();started=false;retryWaiting=true;retryAt=now;
   }
   return;
  }
  if(retryWaiting&&uint32_t(now-retryAt)<60000u)return;
  retryWaiting=false;attemptSynced.store(false);attemptAt=now;started=true;
  sntp_set_time_sync_notification_cb(synced);
  configTime(0,0,"pool.ntp.org","time.google.com");
 }
};
}

// ============================================================================
// 10 | ASYNC WRITER & EVENT GROUPING
// ============================================================================
// Original module: async_archive.h
namespace pq {
// Single producer / single consumer. Fixed internal-RAM queue; never wait in feed().
// Only the consumer calls ArchiveSink. A frozen snapshot stays immutable until released.
class AsyncWriter {
public:
 static constexpr unsigned Q=32, B=128;
 enum Op:uint8_t { BEGIN, DATA, FLUSH, END };
 struct Item { Op op; bool valid; uint16_t n; uint8_t reason; size_t minimum; ArchiveHeader header; LongHistory snapshot; ArchiveRecord data[B]; };
 // Συνδέει την ασύγχρονη ουρά με το αντικείμενο αποθήκευσης.
 explicit AsyncWriter(ArchiveSink& s):sink(s){}
 std::atomic<bool> busy{false}, held{false}, ioFailed{false};
 std::atomic<uint32_t> committed{0}, errors{0}, lastReason{0}, highWater{0};
 // Υπολογίζει τον αριθμό εκκρεμών στοιχείων της SPSC ουράς.
 unsigned pending()const {return (wr.load(std::memory_order_acquire)+Q-rd.load(std::memory_order_acquire))%Q;}
 // Αρχικοποιεί τη συγκεκριμένη συνεδρία ή υπηρεσία.
 bool begin(const LongHistory& h,ArchiveHeader header,size_t minimum){
  if(busy.load()||!h.frozen||pending()!=0)return false;
  Item* p=slot(2);if(!p)return false;
  p->op=BEGIN;p->minimum=minimum;p->header=header;p->snapshot=h;
  ioFailed.store(false);held.store(true);busy.store(true);publish();return true;
 }
 // Υποβάλλει block εγγραφών χωρίς αναμονή.
 bool data(const ArchiveRecord* r,uint16_t n){
  if(!n||n>B||!busy.load()||ioFailed.load())return false;
  Item* p=slot(2);if(!p)return false;p->op=DATA;p->n=n;memcpy(p->data,r,n*sizeof(*r));publish();return true;
 }
 // Προωθεί τα εκκρεμή bytes χωρίς να κλείσει την εγγραφή.
 bool flush(){Item* p=slot(2);if(!p)return false;p->op=FLUSH;publish();return true;}
 // One reserved slot ensures END can be queued even after overflow.
 // Υποβάλλει την τελική εντολή χρησιμοποιώντας τη δεσμευμένη θέση της ουράς.
 bool end(bool valid,uint8_t reason){Item* p=slot(1);if(!p)return false;p->op=END;p->valid=valid;p->reason=reason;publish();return true;}
 // Εκτελεί μία εντολή της ουράς στο writer task.
 bool consume(){
  const unsigned r=rd.load(std::memory_order_relaxed);
  if(r==wr.load(std::memory_order_acquire))return false;
  Item& p=queue[r];bool ending=false,success=false;uint8_t reason=0;
  switch(p.op){
   case BEGIN:{
    crc.reset();footerSeen=false;opened=sink.open(p.minimum);ok=opened;
    if(ok)ok=writeChecked(&p.header,sizeof p.header);
    Frame tmp[256];
    for(uint32_t off=0;ok&&off<p.snapshot.count;){
     uint32_t n=p.snapshot.count-off;if(n>256)n=256;
     for(uint32_t i=0;i<n;++i)if(!p.snapshot.get(off+i,tmp[i])){ok=false;break;}
     if(ok)ok=writeChecked(tmp,n*sizeof(Frame));off+=n;
    }
    // All reads from PSRAM snapshot finished, regardless of I/O result.
    held.store(false,std::memory_order_release);if(ok)sink.flush();break;
   }
   case DATA: if(ok){
    // END must be last. CRC covers header, prehistory, all records and first 12 bytes of footer.
    if(footerSeen||!p.n){ok=false;break;}
    for(unsigned i=0;i<p.n;++i){if(p.data[i].type==REC_END){
     if(i+1!=p.n){ok=false;break;}
     size_t prefix=i*sizeof(ArchiveRecord)+offsetof(ArchiveRecord,value);
     crc.update(p.data,prefix);p.data[i].value=crc.value();footerSeen=true;
    }}
    if(ok)ok=footerSeen?sink.write(p.data,p.n*sizeof(ArchiveRecord)):writeChecked(p.data,p.n*sizeof(ArchiveRecord));
   }break;
   case FLUSH: if(ok)sink.flush();break;
   case END: {
    bool requested=ok&&p.valid&&footerSeen; if(opened){if(requested)sink.flush();success=sink.close(requested)&&requested;}
    opened=false;reason=p.reason;ending=true;break;
   }
  }
  if(!ok)ioFailed.store(true);
  rd.store((r+1)%Q,std::memory_order_release);
  if(ending){lastReason.store(reason);if(success)++committed;else ++errors;busy.store(false,std::memory_order_release);}
  return true;
 }
private:
 Crc32 crc;bool footerSeen=false;
 // Ενημερώνει το CRC και προωθεί τα ίδια bytes στον προορισμό.
 bool writeChecked(const void* p,size_t n){crc.update(p,n);return sink.write(p,n);}
 ArchiveSink& sink; Item queue[Q]{}; std::atomic<unsigned> wr{0},rd{0}; bool ok=false,opened=false;
 // Ελέγχει αν υπάρχει διαθέσιμη θέση στην ουρά.
 Item* slot(unsigned reserve){unsigned w=wr.load(std::memory_order_relaxed),r=rd.load(std::memory_order_acquire);unsigned free=(r+Q-w-1)%Q;return free>=reserve?&queue[w]:nullptr;}
 // Δημοσιεύει το νέο στοιχείο και ενημερώνει το high-water.
 void publish(){unsigned w=wr.load(std::memory_order_relaxed);wr.store((w+1)%Q,std::memory_order_release);unsigned p=pending();if(p>highWater.load())highWater.store(p);}
};

// Runs on the source/analysis task only. Frame indices remain absolute across groups.
struct MultiArchive {
 AsyncWriter& writer; bool enabled=false,active=false,attempted=false,quiet=false,failed=false;
 uint32_t trigger=0,quietSince=0,records=0,groups=0,missed=0,overflows=0,resumes=0,rearms=0,historySkipped=0;
 uint8_t reason=0; ArchiveRecord block[128]{}; uint16_t fill=0; uint32_t groupEventCount=0;
 uint32_t quietFrames=30*FS; // set from validated settings between sessions
 ClockStamp (*clockStamp)()=nullptr;
 // Συνδέει τη διαχείριση ανεξάρτητων ομάδων με τον async writer.
 explicit MultiArchive(AsyncWriter& w):writer(w){}
 // Επαναφέρει την κατάσταση του συγκεκριμένου αντικειμένου για νέα χρήση.
 void reset(){active=attempted=quiet=failed=false;trigger=quietSince=records=groups=missed=overflows=resumes=rearms=historySkipped=0;fill=0;reason=0;groupEventCount=0;}
 // Ελευθερώνει το παγωμένο ιστορικό όταν ολοκληρωθεί η αντιγραφή.
 void resume(Engine& e){
  auto* h=e.longHistory;if(!enabled||!h||!h->frozen||writer.held.load(std::memory_order_acquire))return;
  // The snapshot is released. During its ownership we intentionally did not overwrite it.
  historySkipped+=e.n-h->next;h->clear();h->next=e.n;++resumes;
 }
 // Τερματίζει την αποθήκευση ως αποτυχημένη χωρίς ψευδή οριστικοποίηση.
 void abort(){if(active){writer.end(false,ABORTED);active=false;}fill=0;failed=true;reason=ABORTED;}
 // Προωθεί τις συσσωρευμένες εγγραφές και ελέγχει την επιτυχία.
 bool drain(){if(!fill)return true;if(!writer.data(block,fill)){if(!writer.ioFailed.load())++overflows;abort();return false;}fill=0;return true;}
 // Προσθέτει εγγραφή στο προσωρινό block.
 bool add(ArchiveRecord r){if(!active)return false;block[fill++]=r;++records;return fill<128||drain();}
 // Προσθέτει ένα ανιχνευμένο συμβάν στην ενεργή ομάδα.
 void event(const Event& ev){if(active){++groupEventCount;add({REC_EVENT,ev.ch,ev.kind,0,ev.start,ev.end,uint32_t(lround(ev.extreme*10))});}}
 // Αρχίζει νέα ομάδα και ελέγχει την προϊστορία και τον διαθέσιμο χώρο.
 void start(Engine& e,uint64_t origin,bool replay){
  attempted=true;trigger=e.triggerAt;groupEventCount=0;records=0;fill=0;failed=false;quiet=false;reason=0;
  const auto* h=e.longHistory;
  if(!h||!h->capacity||!h->frozen||h->next!=trigger){++missed;failed=true;return;}
  size_t need=sizeof(ArchiveHeader)+size_t(h->count)*sizeof(Frame)+size_t(RAW_POST+quietFrames/STEP)*sizeof(ArchiveRecord)+256*1024;
  ArchiveHeader header={{'P','Q','E','0','7','L','E','\0'},FS,h->first(),h->count,trigger,origin,(replay?1u:0u)|CRC_FLAG|HYSTERESIS_FLAG,0};
  if(clockStamp){ClockStamp stamp=clockStamp();header.flags|=stamp.flags;header.reserved=stamp.seconds;}
  if(!writer.begin(*h,header,need)){++missed;failed=true;return;}active=true;++groups;
 }
 // Ολοκληρώνει τη συγκεκριμένη συνεδρία ή ομάδα με την κατάλληλη αιτία.
 void finish(Engine& e,uint8_t why){
  if(!active)return;
  for(uint8_t j=0;j<2&&active;++j){const Channel& c=e.c[j];
   if(c.gapQualified)add({REC_EVENT,uint8_t(j+1),GAP,1,c.gapStart,e.n,0});
   if(c.state)add({REC_EVENT,uint8_t(j+1),c.state,1,c.rmsStart,e.n-e.n%STEP,uint32_t(lround(c.extreme*10))});
  }
  if(!active)return;
  // Event records are streamed, independent of the 64-entry serial preview.
  if(!add({REC_END,0,0,why,e.n,quiet?quietSince:0,0})||!drain())return;
  writer.end(true,why);active=false;reason=why;
 }
 // Ενημερώνει την αρχειοθέτηση με το επόμενο αναλυμένο ζεύγος.
 void frame(Engine& e,Frame f,uint64_t origin,bool replay){
  if(!enabled)return;
  if(!attempted&&e.triggered)start(e,origin,replay);
  if(!attempted)return;
  if(active&&writer.ioFailed.load())abort();
  if(active){uint32_t i=e.n-1;
   if(i-trigger<RAW_POST)add({REC_RAW,0,0,0,i,packed(uint16_t(f.a),uint16_t(f.b)),0});
   if(active&&e.n%STEP==0){const Channel& a=e.c[0];const Channel& b=e.c[1];
    add({REC_RMS,a.state,b.state,uint8_t((a.gapQualified?1:0)|(b.gapQualified?2:0)),e.n,packed(uint16_t(lround(a.rms*10)),uint16_t(lround(b.rms*10))),0});}
   if(active&&e.n%(5*FS)==0&&drain()&&!writer.flush()){++overflows;abort();}
  }
  resume(e);
  const bool abnormal=e.c[0].state||e.c[1].state||e.c[0].gapQualified||e.c[1].gapQualified;
  if(abnormal)quiet=false;else if(!quiet){quiet=true;quietSince=e.n;}
  if(quiet&&e.n-quietSince>=quietFrames){
   finish(e,COMPLETE);attempted=false;quiet=false;++rearms;e.triggered=false;
   // Keep the RMS filters, sample index and serial event preview. Never reset time.
  }
 }
};
}

// ============================================================================
// 11 | LITTLEFS STORAGE
// ============================================================================
// Original module: flash_sink.h
namespace pq {
struct FlashSink : ArchiveSink {
 bool mounted=false; File file; unsigned id=0; char path[32]{}; uint32_t writes=0;
 std::atomic<uint32_t> quota{0},lastIssue{STORE_OK},lastMinimum{0},denied{0};
 // Μετρά μόνο ονόματα ολοκληρωμένων αρχείων, όχι τα .part. Δεν τα τροποποιεί.
 int completedCount(){
  if(!mounted)return -1;
  File root=LittleFS.open("/");if(!root||!root.isDirectory())return -1;
  int count=0;
  for(File f=root.openNextFile();f;f=root.openNextFile()){
   const char* n=f.name();if(n&&n[0]=='/')++n;
   if(!f.isDirectory()&&storedArchiveName(n,false))++count;f.close();
  }root.close();return count;
 }
 // Μη καταστροφικός έλεγχος εισόδου. Αποτυχημένη έναρξη δεν διαγράφει δεδομένα.
 StorageIssue admission(size_t minimum){
  uint32_t q=quota.load();size_t available=freeBytes();
  if(!mounted||available<minimum)return storageAdmission(mounted,available,minimum,q,0);
  return storageAdmission(true,available,minimum,q,q?completedCount():0);
 }
 bool reject(StorageIssue issue){lastIssue.store(issue);++denied;return false;}
 // Σχηματίζει το όνομα αρχείου βάσει ID και κατάστασης.
 static void filename(char* out,unsigned n,bool partial){snprintf(out,32,"/e%04u.%s",n,partial?"part":"pqe");}
 // Προσαρτά το LittleFS χωρίς αυτόματη διαμόρφωση.
 bool mount(){mounted=LittleFS.begin(false);return mounted;}
 // Επιστρέφει τον διαθέσιμο χώρο του προσαρτημένου filesystem.
 size_t freeBytes(){if(!mounted)return 0;size_t t=LittleFS.totalBytes(),u=LittleFS.usedBytes();return u<t?t-u:0;}
 // Ανοίγει νέα εγγραφή εφόσον ικανοποιούνται οι προϋποθέσεις.
 bool open(size_t minimum) override {
  lastMinimum.store(uint32_t(minimum));lastIssue.store(STORE_OK);
  const auto decision=admission(minimum);if(decision!=STORE_OK)return reject(decision);
  // Never overwrite an old or interrupted archive.
  char done[32];for(id=1;id<=9999;++id){filename(path,id,true);filename(done,id,false);if(!LittleFS.exists(path)&&!LittleFS.exists(done))break;}
  if(id>9999)return reject(STORE_NO_ID);
  file=LittleFS.open(path,FILE_WRITE);writes=0;if(!file)return reject(STORE_OPEN_FAILED);return true;
 }
 // Προωθεί bytes στον προορισμό και αναφέρει αποτυχία.
 bool write(const void* ptr,size_t n) override {
  if(!file){lastIssue.store(STORE_WRITE_FAILED);return false;}
  size_t written=file.write(static_cast<const uint8_t*>(ptr),n);
  if(++writes%32==0)delay(1);
  const bool ok=written==n && file.getWriteError()==0;if(!ok)lastIssue.store(STORE_WRITE_FAILED);return ok;
 }
 // Προωθεί τα εκκρεμή bytes χωρίς να κλείσει την εγγραφή.
 void flush() override {if(file)file.flush();}
 // Κλείνει την εγγραφή· οριστικοποιεί μόνο αν είναι έγκυρη.
 bool close(bool valid) override {
  if(file){file.flush();if(file.getWriteError()){valid=false;lastIssue.store(STORE_WRITE_FAILED);}file.close();}
  if(!valid){if(lastIssue.load()==STORE_OK)lastIssue.store(STORE_NOT_FINALIZED);return false;}
  char done[32];filename(done,id,false);
  if(LittleFS.exists(done)||!LittleFS.rename(path,done)){lastIssue.store(STORE_RENAME_FAILED);return false;}
  return true;
 }
 // Εντοπίζει οριστικοποιημένο ή ημιτελές αρχείο βάσει ID.
 bool find(unsigned n,char* out){if(!mounted||n==0||n>9999)return false;filename(out,n,false);if(LittleFS.exists(out))return true;filename(out,n,true);return LittleFS.exists(out);}
};
}

// ============================================================================
// 12 | CONFIGURATION
// ============================================================================
// Original module: settings.h
namespace pq {
struct Settings {
 uint32_t pre=30, post=30, duration=300;
 // Ελέγχει τα επιτρεπόμενα όρια των ρυθμίσεων.
 bool valid() const {return pre>=5&&pre<=120&&post>=5&&post<=120&&duration>=1&&duration<=600;}
 // Υπολογίζει το ενδεικτικό ασυμπίεστο μέγεθος μιας ομάδας.
 uint64_t estimatedBytes() const {return uint64_t(pre)*40000+160000+uint64_t(post+duration)*1600+184;}
};
static_assert(sizeof(Settings)==12,"settings layout");
}

// ============================================================================
// 13 | ISOLATED SOFTWARE SELF-TEST
// ============================================================================
// Original module: validation.h
namespace pq {
struct Validation {
 uint32_t frames=0;
 bool allocated=false,crc=false,codec=false,ring=false,normal=false,hysteresis=false;
 // Ο αυτοέλεγχος περνά μόνο όταν επιτύχουν όλοι οι επιμέρους έλεγχοι.
 bool pass()const{return allocated&&crc&&codec&&ring&&normal&&hysteresis;}
};
// Isolated synthetic CPU self-test: no existing session, filesystem or GPIO is touched.
inline Validation validate(void(*yieldFn)());
// Εκτελεί ανεξάρτητο συνθετικό αυτοέλεγχο χωρίς πρόσβαση στις καταγραφές.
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
 // Έλεγχος εισόδου, παραμονής, εξόδου και άμεσων μεταβάσεων.
 r.hysteresis=classifyRms(0,149)==SAG&&classifyRms(SAG,152)==SAG&&classifyRms(SAG,155)==0
  &&classifyRms(0,271)==SWELL&&classifyRms(SWELL,268)==SWELL&&classifyRms(SWELL,265)==0
  &&classifyRms(0,22)==RMS_LOSS&&classifyRms(RMS_LOSS,24)==RMS_LOSS&&classifyRms(RMS_LOSS,25)==SAG
  &&classifyRms(SAG,22)==RMS_LOSS&&classifyRms(SWELL,22)==RMS_LOSS
  &&classifyRms(RMS_LOSS,280)==SWELL&&classifyRms(SWELL,149)==SAG;
 return r;
}
}

// ============================================================================
// 14 | EMBEDDED WEB INTERFACE (HTML / CSS / JAVASCRIPT)
// ============================================================================
// Original module: web_ui.h

// Browser parses archives locally. No external scripts or ADC access.
static const char PAGE[] PROGMEM=R"VOLTWEB(<!doctype html>
<html lang="el"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>VoltScope S3 V1.5-rc1</title>
<style>
:root{color-scheme:dark;--bg:#101820;--panel:#19252f;--line:#354956;--txt:#e8f0f3;--muted:#a9bcc8;--blue:#69b8ff;--orange:#ffc06d}*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font:15px system-ui,sans-serif}main{max-width:1080px;margin:auto;padding:20px}h1{font-size:26px;margin:0}h2{font-size:18px;margin:0 0 14px}small,.muted{color:var(--muted)}section{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:18px;margin:16px 0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:16px}label{display:block;margin:10px 0}input[type=range]{width:100%;accent-color:var(--blue)}output{float:right;font-weight:600}button,select,input[type=file]{font:inherit;color:var(--txt);background:#263b49;border:1px solid #486376;padding:9px 12px;border-radius:7px;max-width:100%}button{cursor:pointer;margin:4px 4px 4px 0}button:disabled{opacity:.5;cursor:default}a{color:var(--blue)}.metric{font-size:24px;font-weight:650}canvas{width:100%;height:280px;background:#111b23;border:1px solid var(--line);border-radius:8px;display:block;margin-top:8px;touch-action:pan-y}.legend{display:flex;gap:18px;flex-wrap:wrap;margin:8px 0}.blue{color:var(--blue)}.orange{color:var(--orange)}.scroll{overflow:auto}table{width:100%;border-collapse:collapse;font-size:13px;text-align:left}td,th{padding:9px;border-bottom:1px solid var(--line);white-space:nowrap}#message{min-height:1.6em;white-space:pre-wrap}#events tr{cursor:pointer}#events tr:hover{background:#304350}header{border-bottom:1px solid var(--line);padding-bottom:14px}.controls{display:flex;align-items:center;gap:6px;flex-wrap:wrap}.number{font-variant-numeric:tabular-nums} @media(max-width:600px){main{padding:12px}section{padding:12px}canvas{height:235px}}
</style><section id="pinPanel" style="max-width:420px;margin:32px auto"><h2>VoltScope S3 · PIN</h2><p class="muted">Τοπική δοκιμαστική πρόσβαση.</p><form id="pinForm"><label>PIN <input id="pinInput" type="password" inputmode="numeric" maxlength="5" autocomplete="off" required></label><button type="submit">Είσοδος</button></form><p id="pinMessage" role="status"></p></section><main id="app" hidden><header><h1>VoltScope S3 <small>V1.5-rc1</small></h1><p class="muted">Dual-channel archive analyzer · USB replay / synthetic data only</p><div id="status" aria-live="polite">Σύνδεση…</div></header>
<section><h2>Αξιοπιστία και διαγνωστικά</h2><p class="muted">Μετρητές από την εκκίνηση ή τη συνεδρία. Τα .part διατηρούνται και δεν επιδιορθώνονται αυτόματα.</p><div id="diagnostics" class="scroll">—</div><button id="diagRefresh">Ανανέωση διαγνωστικών</button></section>
<section><h2>Ρολόι συστήματος · RTC / NTP</h2><div class="grid"><div><small>Ώρα Ελλάδας</small><div class="metric" id="clockLocal">—</div></div><div><small>UTC / τελευταία ρύθμιση</small><div id="clockUtc">—</div><div class="muted" id="clockSync">—</div></div></div><p id="clockState" class="muted">Μη συγχρονισμένο</p><p class="muted">Αυτόματος συγχρονισμός από τη συσκευή που ανοίγει τη σελίδα, όταν η ώρα είναι άγνωστη. Το NTP έχει προτεραιότητα όσο εκτελείται προσπάθεια συγχρονισμού. Αν δεν απαντήσει, επιτρέπεται η ώρα του browser.</p><button id="clockBrowser">Χειροκίνητος συγχρονισμός από browser</button><details><summary>Προαιρετικό NTP μέσω Wi-Fi</summary><p class="muted">Για σύνδεση σε έμπιστο Wi-Fi δώσε SSID και κωδικό μόνο μέσω USB Serial Monitor. Ο κωδικός δεν μεταφέρεται μέσω του ανοικτού AP και δεν αποθηκεύεται για επόμενη εκκίνηση. Το NTP ξεκινά αυτόματα όταν συνδεθεί το STA. Η σύνδεση μπορεί να αλλάξει το κανάλι του AP.</p><button id="clockStop">Διακοπή NTP / STA</button></details><div id="clockMessage" role="status"></div><p class="muted">Η ώρα των αρχείων είναι ώρα επεξεργασίας στο trigger, όχι η ημερομηνία του αρχικού ηλεκτρικού συμβάντος. Ο σχετικός χρόνος των δειγμάτων παραμένει ανεξάρτητος.</p></section>
<section><h2>Ρυθμίσεις καταγραφής</h2><div class="grid">
<label>Προϊστορία <output id="preV">30 s</output><input id="pre" type="range" min="5" max="120" step="5" value="30"></label>
<label>Μετά την επαναφορά <output id="postV">30 s</output><input id="post" type="range" min="5" max="120" step="5" value="30"></label>
<label>Διάρκεια δοκιμής <output id="durationV">5:00</output><input id="duration" type="range" min="1" max="600" step="1" value="300"></label></div>
<div class="grid"><div><small>PSRAM / προϊστορία</small><div class="metric" id="ram">1.20 MB</div></div><div><small>Εκτίμηση χωρίς συμπίεση</small><div class="metric" id="size">1.89 MB</div></div><div><small>Θεωρητικά αρχεία χωρίς συμπίεση</small><div class="metric" id="capacity">—</div></div></div>
<p class="muted">Η διάρκεια αφορά το συνθετικό σενάριο και την εκτίμηση, όχι όριο πραγματικής εισαγωγής. RMS ανά 10 ms. Η συμπίεση εξαρτάται από τα δεδομένα. Η εκτίμηση δεν περιλαμβάνει overhead LittleFS/blocks.</p><div class="controls"><button id="save">Αποθήκευση ρυθμίσεων</button><button id="defaults">Προεπιλογές</button><button id="demo">Δοκιμή και αρχειοθέτηση</button></div><div id="message" role="status"></div></section>
<section><h2>Αρχεία συμβάντων · File Manager</h2><p id="storageSummary" class="muted">Χώρος: —</p><p id="storageState" class="muted" role="status">Κατάσταση: —</p><p class="muted">Διατήρηση χωρίς αυτόματη διαγραφή. Προαιρετικό μέγιστο πλήθος .pqe: όταν επιτευχθεί, σταματά η αποθήκευση νέων αρχείων έως ότου ελευθερωθεί χώρος ή αυξηθεί το όριο. Τα .part δεν διαγράφονται ούτε προάγονται αυτόματα.</p><label>Μέγιστο πλήθος .pqe (0 = χωρίς όριο) <input id="quota" type="number" min="0" max="9999" step="1" value="0"></label><button id="quotaSave">Αποθήκευση ορίου</button><p class="muted">Η ελάχιστη κράτηση χώρου δεν εγγυάται ότι χωρά ολόκληρη η ομάδα. Η σειρά IDs δεν δηλώνει ηλικία.</p><button id="refresh">Ανανέωση λίστας</button> <input type="file" id="local" accept=".pqe,.part" aria-label="Άνοιγμα τοπικού PQE αρχείου"><div id="fileNotice" role="status" class="muted"></div><div id="files" class="scroll"></div></section>
<section><h2>Ανάλυση κυματομορφών</h2><div id="meta" class="muted">Επίλεξε αρχείο.</div><div class="legend"><span class="blue">● CH1</span><span class="orange">● CH2</span></div><div class="controls"><button id="all">Σύνολο</button><button id="trigger">Trigger ±50 ms</button><button id="zin">Zoom +</button><button id="zout">Zoom −</button><button id="left">◀</button><button id="right">▶</button><span id="range" class="muted"></span></div><canvas id="wave" aria-label="Κυματομορφή δύο καναλιών"></canvas><p class="muted">Πλήρη δείγματα πριν και για 1 s μετά το trigger. Τα υπόλοιπα δεν έχουν raw κυματομορφή.</p><canvas id="rms" aria-label="Ιστορικό RMS"></canvas><p class="muted">Κλικ σε εγγραφή για εστίαση. Ο χρόνος είναι σχετικός με το trigger. GAP: όρια στο πλέγμα δειγμάτων, με επιβεβαίωση διάρκειας. RMS: δεξιό άκρο παραθύρου 20 ms, ενημέρωση κάθε 10 ms· όχι ακριβής χρόνος φυσικής μεταβολής. OPEN: διάρκεια μέχρι την τελευταία ένδειξη, όχι επιβεβαιωμένη λήξη.</p><div class="scroll"><table><thead><tr><th>CH</th><th>Τύπος</th><th>Κατάσταση</th><th>Χρόνος έναρξης (s)</th><th>Χρόνος λήξης / τελευταίος (s)</th><th>Διάρκεια / ελάχιστη (ms)</th><th>Ακραίο RMS (V)</th><th>Βάση χρόνου</th></tr></thead><tbody id="events"></tbody></table></div></section></main>
<script>
'use strict';const $=id=>document.getElementById(id);let free=null, saved=null, busy=false, file=null, view=null;
const K=['NORMAL','GAP','SAG','SWELL','RMS_LOSS'];
const clockNames=['UNKNOWN','BROWSER','NTP'];
let accessPin='',unlocked=false,unlockPending=false;
let autoClockPending=false,autoClockRetryAt=0,fileListPending=false,fileMutationPending=false,lastCommitted=null;
// Μορφοποιεί UTC σε τοπική ώρα Ελλάδας.
function greekTime(sec){return sec?new Intl.DateTimeFormat('el-GR',{timeZone:'Europe/Athens',dateStyle:'short',timeStyle:'medium'}).format(new Date(sec*1000)):'—'}
// Μορφοποιεί UTC σε ISO 8601.
function isoTime(sec){return sec?new Date(sec*1000).toISOString():'—'}
// Αποκωδικοποιεί την αποθηκευμένη πηγή ώρας.
function archiveClockInfo(sec,flags){let bits=flags&6;return sec>=1577836800&&sec<=4102444799&&(bits===2||bits===4)?{seconds:sec,source:bits===2?'BROWSER':'NTP'}:{seconds:0,source:'UNKNOWN'}}
// Αυτόματος συγχρονισμός μόνο όταν δεν έχει οριστεί ώρα και δεν εκτελείται συνεδρία.
async function maybeAutoClock(c){
 if(c.utc||!c.browserAllowed||busy||autoClockPending||performance.now()<autoClockRetryAt)return c;
 autoClockPending=true;autoClockRetryAt=performance.now()+10000;
 try{
  const utc=Math.floor(Date.now()/1000);
  if(utc<1577836800||utc>4102444799)throw Error('Μη έγκυρη ώρα συσκευής');
  const next=await api('/api/clock/browser',{method:'POST',body:new URLSearchParams({utc:String(utc),auto:'1'})});
  $('clockMessage').textContent='Αυτόματος συγχρονισμός: '+greekTime(next.utc);
  return next;
 }catch(e){$('clockMessage').textContent='Αυτόματος συγχρονισμός σε αναμονή: '+e.message;return c}
 finally{autoClockPending=false}
}
// Ανανεώνει τις ενδείξεις του ρολογιού.
async function clockStatus(){try{
 let c=await api('/api/clock');c=await maybeAutoClock(c);$('clockLocal').textContent=greekTime(c.utc);$('clockUtc').textContent=isoTime(c.utc);$('clockSync').textContent='Τελευταίος συγχρονισμός: '+greekTime(c.lastSync);
 $('clockState').textContent=(clockNames[c.source]||'UNKNOWN')+' · '+(c.online?'Wi-Fi connected':'Τοπικό AP / offline')+' · NTP '+c.ntpState+(c.source===2&&c.ntpState!=='SYNCED'?' / holdover':'');
 $('clockBrowser').disabled=busy||!c.browserAllowed;$('clockStop').disabled=busy||!c.ntp;
 }catch(e){$('clockState').textContent='Clock unavailable: '+e.message}}
// Υποβάλλει αίτημα ρύθμισης ρολογιού.
async function clockAction(path,body){try{await api(path,{method:'POST',body:new URLSearchParams(body)});$('clockMessage').textContent='Η εντολή έγινε δεκτή. Έλεγξε την κατάσταση του ρολογιού.';await clockStatus()}catch(e){$('clockMessage').textContent=e.message}}
$('clockBrowser').onclick=()=>clockAction('/api/clock/browser',{utc:Math.floor(Date.now()/1000)});
$('clockStop').onclick=()=>clockAction('/api/clock/stop',{});
// Διαβάζει τις τρεις χρονικές ρυθμίσεις από τη φόρμα.
function values(){return {pre:+$('pre').value,post:+$('post').value,duration:+$('duration').value}}
// Ενημερώνει τη φόρμα με αποθηκευμένες ρυθμίσεις.
function set(v){for(const k of ['pre','post','duration'])$(k).value=v[k];calc()}
// Υπολογίζει τις ενδεικτικές ανάγκες μνήμης και χώρου.
function calc(){let v=values(),n=v.pre*40000+160000+(v.post+v.duration)*1600+184; $('preV').textContent=v.pre+' s';$('postV').textContent=v.post+' s';$('durationV').textContent=Math.floor(v.duration/60)+':'+String(v.duration%60).padStart(2,'0');$('ram').textContent=(v.pre*.04).toFixed(2)+' MB';$('size').textContent=(n/1e6).toFixed(2)+' MB';$('capacity').textContent=free===null?'—':Math.floor(free/n);}
for(const k of ['pre','post','duration'])$(k).addEventListener('input',calc);
// Εμφανίζει μήνυμα κατάστασης.
function msg(s){$('message').textContent=s}
// Υποβάλλει αίτημα HTTP και ελέγχει την απάντηση.
// Το PIN παραμένει στη μνήμη της σελίδας, όχι στη διεύθυνση URL ή σε persistent storage.
async function request(url,opts={}){
 const r=await fetch(url,{...opts,cache:'no-store',headers:{'X-VoltScope':'1','X-VoltScope-Pin':accessPin}});
 if(!r.ok)throw Error(await r.text());return r;
}
async function api(url,opts){return (await request(url,opts)).json()}
// Κάθε API ελέγχει το PIN στον ESP32, όχι μόνο στην οθόνη εισόδου.
async function unlock(pin){
 if(unlockPending||unlocked)return;
 unlockPending=true;accessPin=pin;
 try{
  await api('/api/clock');unlocked=true;
  $('pinPanel').hidden=true;$('app').hidden=false;
  await status(true);await list();await clockStatus();await diagnostics();
 }catch(e){if(!unlocked)accessPin='';$('pinMessage').textContent='Αποτυχία: '+e.message}
 finally{unlockPending=false}
}
$('pinForm').onsubmit=e=>{e.preventDefault();const p=$('pinInput').value;$('pinInput').value='';void unlock(p)};
// Ανανεώνει την κατάσταση σύνδεσης και αρχειοθέτησης.
async function status(initial=false){try{
 const wasBusy=busy;let s=await api('/api/status');busy=s.busy;free=s.free;
 if(initial){saved=s.settings;set(saved);$('quota').value=String(s.quota)}
 $('status').textContent=(s.busy?'Επεξεργασία / εγγραφή':'Έτοιμο')+' · '+(s.mounted?'LittleFS '+(free===null?'—':(free/1048576).toFixed(2)+' MiB ελεύθερα'):'LittleFS μη διαθέσιμο')+' · saved '+s.committed+' · errors '+s.errors+' · missed '+s.missed+' · overflows '+s.overflows;
 $('storageSummary').textContent=free===null||s.total===null?'Χώρος: '+(s.busy?'ενεργή συνεδρία':'μη διαθέσιμος'):'LittleFS: '+((s.total-free)/1048576).toFixed(2)+' / '+(s.total/1048576).toFixed(2)+' MiB σε χρήση · '+(free/1048576).toFixed(2)+' MiB ελεύθερα';
 $('storageState').textContent='Κατάσταση: '+s.storageState+' · .pqe: '+(s.completedFiles<0?'—':s.completedFiles)+' / '+(s.quota||'χωρίς όριο')+' · ελάχιστη κράτηση '+(s.minimumBytes/1048576).toFixed(2)+' MiB · τελευταία αποθήκευση: '+s.storageLast;
 $('quotaSave').disabled=busy||!s.mounted;$('save').disabled=busy;$('demo').disabled=busy||!s.mounted||s.storageState!=='OK';calc();
 for(const b of document.querySelectorAll('[data-delete]'))b.disabled=busy||fileMutationPending;
 if(!initial&&s.mounted&&!busy&&(wasBusy||lastCommitted!==null&&lastCommitted!==s.committed))void list();
 lastCommitted=s.committed;
 }catch(e){$('status').textContent='Σφάλμα σύνδεσης: '+e.message}}
$('quotaSave').onclick=async()=>{try{
 const q=Number($('quota').value);if($('quota').value.trim()===''||!Number.isInteger(q)||q<0||q>9999)throw Error('Επιτρεπτό όριο 0–9999');
 const r=await api('/api/storage/quota',{method:'POST',body:new URLSearchParams({quota:String(q)})});$('quota').value=String(r.quota);$('fileNotice').textContent='Αποθηκεύτηκε το όριο. Δεν διαγράφηκε κανένα αρχείο.';await status();
 }catch(e){$('fileNotice').textContent=e.message}};
$('defaults').onclick=()=>set({pre:30,post:30,duration:300});
$('save').onclick=async()=>{try{let v=values();let r=await api('/api/settings',{method:'POST',body:new URLSearchParams(v)});saved=r.settings;set(saved);msg('Αποθηκεύτηκαν οι ρυθμίσεις. Ισχύουν για την επόμενη συνεδρία.');await status()}catch(e){msg(e.message)}};
$('demo').onclick=async()=>{try{let v=values();if(!saved||Object.keys(v).some(k=>v[k]!==saved[k]))throw Error('Αποθήκευσε πρώτα τις ρυθμίσεις.');await api('/api/demo',{method:'POST'});msg('Ξεκίνησε συνθετική δοκιμή, όχι πραγματική μέτρηση. Ανανέωσε τα αρχεία όταν ολοκληρωθεί.');await status()}catch(e){msg(e.message)}};
// Φορτώνει τη λίστα των διαθέσιμων αρχείων.
// Διαγραφή μόνο μετά από ρητή επιβεβαίωση, με έλεγχο του μεγέθους που είδε ο χρήστης.
async function deleteArchive(f){
 if(busy||fileMutationPending)return;
 if(!confirm('Οριστική διαγραφή '+f.name+' ('+f.bytes+' bytes);'+(f.name.endsWith('.part')?' Το αρχείο είναι ημιτελές.':'')))return;
 fileMutationPending=true;for(const b of document.querySelectorAll('[data-delete]'))b.disabled=true;
 try{
  await api('/api/file/delete',{method:'POST',body:new URLSearchParams({name:f.name,bytes:String(f.bytes),confirm:'DELETE'})});
  $('fileNotice').textContent='Διαγράφηκε '+f.name+'. Τυχόν ήδη ανοικτό γράφημα παραμένει στη μνήμη του browser.';
 }catch(e){$('fileNotice').textContent='Η διαγραφή δεν επιβεβαιώθηκε: '+e.message}
 finally{fileMutationPending=false;await list();await status()}
}
// Εμφανίζει ολοκληρωμένα και ημιτελή αρχεία σε χωριστές ομάδες. ID != χρονολογική σειρά.
async function list(){
 if(fileListPending||fileMutationPending)return;fileListPending=true;
 try{
  const a=await api('/api/files'),root=$('files');root.replaceChildren();
  if(!a.length){root.textContent='Δεν υπάρχουν αρχεία.';return}
  for(const [suffix,label] of [['.pqe','Ολοκληρωμένα'],['.part','Ημιτελή / προς έλεγχο']]){
   const group=a.filter(f=>f.name.endsWith(suffix)).sort((x,y)=>x.name.localeCompare(y.name));
   if(!group.length)continue;
   const h=document.createElement('h3');h.textContent=label+' ('+group.length+')';root.append(h);
   for(const f of group){
    const row=document.createElement('div'),b=document.createElement('button'),link=document.createElement('a'),del=document.createElement('button');
    b.textContent=(f.name.endsWith('.part')?'Έλεγχος / ανάγνωση ':'Άνοιγμα ')+f.name+' · '+(f.bytes/1e6).toFixed(3)+' MB';
    b.onclick=async()=>{try{msg('Ανάγνωση '+f.name);let r=await request('/api/file?name='+encodeURIComponent(f.name));openFile(await r.arrayBuffer(),f.name);msg('')}catch(e){msg(e.message)}};
    link.href='#';link.textContent='Λήψη';link.onclick=async e=>{e.preventDefault();try{
     const r=await request('/api/file?name='+encodeURIComponent(f.name)),url=URL.createObjectURL(await r.blob()),a=document.createElement('a');
     a.href=url;a.download=f.name;document.body.append(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(url),2000);
    }catch(err){msg(err.message)}};
    del.textContent='Διαγραφή';del.setAttribute('data-delete','1');del.disabled=busy||fileMutationPending;del.onclick=()=>deleteArchive(f);
    row.className='controls';row.append(b,link,del);root.append(row);
   }
  }
 }catch(e){$('files').textContent=e.message}
 finally{fileListPending=false}
}
$('refresh').onclick=list;$('local').onchange=async e=>{try{let f=e.target.files[0];if(!f)return;if(f.size>16*1024*1024)throw Error('Αρχείο >16 MiB');openFile(await f.arrayBuffer(),f.name)}catch(e){msg(e.message)}};
// Υπολογίζει CRC32 στον browser.
function crc32(bytes){let c=0xffffffff;for(let b of bytes){c^=b;for(let i=0;i<8;i++)c=(c>>>1)^((c&1)?0xedb88320:0)}return (c^0xffffffff)>>>0}
// Εμφανίζει τους διαγνωστικούς μετρητές.
async function diagnostics(){try{let d=await api('/api/diagnostics');let root=$('diagnostics'),table=document.createElement('table');
const names={reset:'Αιτία τελευταίου reset',resetCode:'Κωδικός reset',uptimeSec:'Uptime (s)',heapFree:'Ελεύθερη εσωτερική RAM (B)',heapMin:'Ελάχιστη ελεύθερη RAM (B)',psramFree:'Ελεύθερη PSRAM (B)',queuePending:'Εκκρεμή blocks',queueHighWater:'Μέγιστη πληρότητα ουράς',writerTimeouts:'Timeouts writer',rejectedRows:'Απορριφθείσες γραμμές CSV',historySkipped:'Ζεύγη εκτός ring κατά snapshot',rearms:'Επανοπλίσεις',previewDropped:'Εγγραφές εκτός serial preview',bootPartials:'.part στην εκκίνηση',partials:'.part τώρα',storageDenied:'Απορριφθείσες ενάρξεις storage',storageLast:'Τελευταία κατάσταση storage',lastMinimumBytes:'Τελευταία ελάχιστη κράτηση (B)',writerErrors:'Σφάλματα writer',missed:'Μη αποθηκευμένες ομάδες',overflows:'Υπερχειλίσεις ουράς'};
for(let [k,label] of Object.entries(names)){let tr=document.createElement('tr');for(let v of [label,d[k]===-1?'Μη διαθέσιμο':d[k]]){let td=document.createElement('td');td.textContent=v;tr.append(td)}table.append(tr)}root.replaceChildren(table);
}catch(e){$('diagnostics').textContent=e.message}}
$('diagRefresh').onclick=diagnostics;
// Αποσυμπιέζει και ελέγχει το περίβλημα PQZ08LE.
function unwrapPQZ(buf){
 let d=new DataView(buf),bytes=new Uint8Array(buf);if(bytes.length<8||String.fromCharCode(...bytes.slice(0,8))!=='PQZ08LE\0')return {buf,wrapper:'UNPACKED_LEGACY'};
 let blocks=[],total=0,i=8,wrapper='PACKED_PARTIAL';
 while(i+4<=bytes.length){
  let raw=d.getUint16(i,true),packed=d.getUint16(i+2,true);i+=4;
  if(!raw){if(packed||i!==bytes.length)throw Error('Invalid wrapper terminator');wrapper='PACKED_COMPLETE';break}
  if(raw>2048||packed>=raw)throw Error('Invalid block lengths');let n=packed||raw;
  if(total+raw>32*1024*1024)throw Error('Expanded archive exceeds 32 MiB');if(i+n>bytes.length)break;
  let input=bytes.subarray(i,i+n);i+=n;let out=new Uint8Array(raw);
  if(!packed)out.set(input);else{let p=0,o=0;while(p<n){let t=input[p++],k=(t&127)+(t<128?1:3);if(k>raw-o)throw Error('Block output overflow');if(t<128){if(p+k>n)throw Error('Truncated literal');out.set(input.subarray(p,p+k),o);p+=k;o+=k}else{if(p+2>n)throw Error('Truncated match');let dist=input[p]|input[p+1]<<8;p+=2;if(!dist||dist>o)throw Error('Invalid backward distance');while(k--){out[o]=out[o-dist];o++}}}if(o!==raw)throw Error('Block length mismatch')}
  blocks.push(out);total+=raw;
 }
 let result=new Uint8Array(total),pos=0;for(let b of blocks){result.set(b,pos);pos+=b.length}return {buf:result.buffer,wrapper};
}
// Αναλύει τα bytes PQE και επαληθεύει το CRC.
function parsePQE(buf){let stored=buf.byteLength;if(stored>16*1024*1024)throw Error('File exceeds 16 MiB');let unwrapped=unwrapPQZ(buf);buf=unwrapped.buf;let wrapper=unwrapped.wrapper;let d=new DataView(buf);if(d.byteLength<40)throw Error('Incomplete header');let magic=String.fromCharCode(...new Uint8Array(buf,0,8));let fs=d.getUint32(8,true),first=d.getUint32(12,true),count=d.getUint32(16,true),trigger=d.getUint32(20,true);let checked=magic==='PQE07LE\0',flag=!!(d.getUint32(32,true)&8);if((!checked&&magic!=='PQE04LE\0')||checked!==flag||fs!==10000||count>1200000||first+count!==trigger)throw Error('Invalid PQE header');let integrity=checked?'CRC_UNVERIFIED_PARTIAL':'LEGACY_NO_CRC';let n=Math.min(count,Math.floor((d.byteLength-40)/4));let raw={t:new Float64Array(n+10000),a:new Float32Array(n+10000),b:new Float32Array(n+10000),n:0},rms={t:[],a:[],b:[]},events=[],status='PARTIAL_NO_FOOTER';let at=40;const t=i=>(i-trigger)/fs;
// Προσθέτει ένα ζεύγος στις σειρές γραφήματος.
function rawPush(i,a,b){if(raw.n>=raw.t.length)throw Error('Too many raw records');let j=raw.n++;raw.t[j]=t(i);raw.a[j]=a/10;raw.b[j]=b/10}
for(let i=0;i<n;i++,at+=4)rawPush(first+i,d.getInt16(at,true),d.getInt16(at+2,true));let end=t(first+n);
if(n===count)for(;at+16<=d.byteLength;at+=16){let type=d.getUint8(at),ch=d.getUint8(at+1),kind=d.getUint8(at+2),flags=d.getUint8(at+3),idx=d.getUint32(at+4,true),arg=d.getUint32(at+8,true),val=d.getUint32(at+12,true);end=Math.max(end,t(idx));if(type===1){rms.t.push(t(idx));rms.a.push((arg&65535)/10);rms.b.push((arg>>>16)/10)}else if(type===2){rawPush(idx,(arg<<16)>>16,arg>>16)}else if(type===3){if(arg<idx)throw Error('Invalid event indices');events.push({ch,kind,open:!!(flags&1),start:t(idx),end:t(arg),extreme:kind===1?null:val/10});end=Math.max(end,t(arg))}else if(type===4){status=({1:'COMPLETE',2:'INPUT_END',3:'ABORTED'})[flags]||'UNKNOWN';if(at+16!==d.byteLength){status='INVALID_TRAILING_DATA';if(checked)throw Error('CRC archive has trailing data')}if(checked){if(crc32(new Uint8Array(buf,0,at+12))!==val)throw Error('CRC32 mismatch');integrity='CRC_OK'}break}else throw Error('Unknown record type '+type)}
if(wrapper==='PACKED_COMPLETE'&&integrity!=='CRC_OK')throw Error('Complete wrapper lacks verified PQE07 footer');return {raw,rms,events,status,min:t(first),max:Math.max(end,t(first)+.001),count,n,integrity,wrapper,stored,expanded:buf.byteLength,hysteresis:!!(d.getUint32(32,true)&16),clock:archiveClockInfo(d.getUint32(36,true),d.getUint32(32,true))};}
// Ανοίγει αρχείο και ενημερώνει γραφήματα και συμβάντα.
function openFile(buf,name){let p;try{p=parsePQE(buf)}catch(e){file=null;view=null;$('meta').textContent=name+' · INVALID: '+e.message;$('events').replaceChildren();for(let id of ['wave','rms']){let c=$(id);c.getContext('2d').clearRect(0,0,c.width,c.height)}throw e}file=p;view=[p.min,p.max];$('meta').textContent=name+' · '+p.status+' · '+p.integrity+' · '+p.wrapper+' · '+(p.stored/1e6).toFixed(3)+' MB / '+(p.expanded/1e6).toFixed(3)+' MB expanded'+(name.endsWith('.part')?' · NOT FINALIZED':'')+' · '+p.n+'/'+p.count+' pre pairs · '+p.events.length+' event records · '+(p.hysteresis?'RMS profile V1.3 hysteresis':'RMS profile not marked')+' · '+(p.clock.seconds?'Processing: '+greekTime(p.clock.seconds)+' ('+p.clock.source+', '+isoTime(p.clock.seconds)+')':'Processing time: unknown');let body=$('events');body.replaceChildren();for(let e of p.events){let tr=document.createElement('tr');for(let s of [e.ch,K[e.kind]||'UNKNOWN',e.open?'OPEN':'CLOSED',e.start.toFixed(4),e.end.toFixed(4),(e.open?'≥ ':'')+((e.end-e.start)*1000).toFixed(1),e.extreme===null?'—':e.extreme.toFixed(1),e.kind===1?'Sample grid':'RMS window end']){let td=document.createElement('td');td.textContent=s;tr.append(td)}tr.onclick=()=>{let span=Math.max(.1,e.end-e.start);setView(e.start-span*.15,e.end+span*.15)};body.append(tr)}draw()}
// Εφαρμόζει νέο ορατό χρονικό διάστημα.
function setView(a,b){if(!file)return;let span=Math.max(.001,Math.min(file.max-file.min,b-a));a=Math.max(file.min,Math.min(a,file.max-span));view=[a,a+span];draw()}
// Βρίσκει τον πρώτο δείκτη με χρόνο μεγαλύτερο ή ίσο από το ζητούμενο.
function lower(t,n,v){let a=0,b=n;while(a<b){let m=(a+b)>>>1;if(t[m]<v)a=m+1;else b=m}return a}
// Σχεδιάζει τα δύο κανάλια στον κοινό άξονα χρόνου.
function plot(id,series,n,title,limit,step){let c=$(id),dpr=window.devicePixelRatio||1,w=Math.max(280,c.clientWidth),h=c.clientHeight;c.width=w*dpr;c.height=h*dpr;let g=c.getContext('2d');g.scale(dpr,dpr);let l=56,r=w-12,top=28,bottom=h-28,pw=r-l,ph=bottom-top;g.font='12px system-ui';g.fillStyle='#a9bcc8';g.fillText(title,12,17);if(!view)return;let [a,b]=view;const x=t=>l+(t-a)/(b-a)*pw,y=v=>bottom-(v-limit[0])/(limit[1]-limit[0])*ph;g.strokeStyle='#354956';for(let j=0;j<=4;j++){let v=limit[0]+(limit[1]-limit[0])*j/4;g.beginPath();g.moveTo(l,y(v));g.lineTo(r,y(v));g.stroke();g.fillText(v.toFixed(0),5,y(v)+4);let t=a+(b-a)*j/4;g.fillText(t.toFixed((b-a)<1?3:1),Math.min(r-35,x(t)),h-8)}g.save();g.beginPath();g.rect(l,top,pw,ph);g.clip();if(a<=0&&b>=0){g.strokeStyle='#e98786';g.setLineDash([4,3]);g.beginPath();g.moveTo(x(0),top);g.lineTo(x(0),bottom);g.stroke();g.setLineDash([])}
let start=lower(series.t,n,a),end=lower(series.t,n,b+1e-10);for(let k of ['a','b']){g.strokeStyle=k==='a'?'#69b8ff':'#ffc06d';g.lineWidth=1.2;g.beginPath();if(end-start<=pw*3){for(let i=start;i<end;i++){let px=x(series.t[i]),py=y(series[k][i]);if(i===start||series.t[i]-series.t[i-1]>step*1.5)g.moveTo(px,py);else g.lineTo(px,py)}}else{let i=start;while(i<end){let bin=Math.floor(x(series.t[i])),lo=series[k][i],hi=lo;i++;while(i<end&&Math.floor(x(series.t[i]))===bin){lo=Math.min(lo,series[k][i]);hi=Math.max(hi,series[k][i]);i++}g.moveTo(bin,y(lo));g.lineTo(bin,y(hi))}}g.stroke()}g.restore();}
// Ανανεώνει τα γραφήματα raw και RMS.
function draw(){if(!file||!view)return;let [a,b]=view;$('range').textContent=a.toFixed(3)+' … '+b.toFixed(3)+' s';let maxRaw=400,maxRms=300;for(let i=0;i<file.raw.n;i++){maxRaw=Math.max(maxRaw,Math.abs(file.raw.a[i]),Math.abs(file.raw.b[i]))}for(let i=0;i<file.rms.t.length;i++){maxRms=Math.max(maxRms,file.rms.a[i],file.rms.b[i])}plot('wave',file.raw,file.raw.n,'Raw · V',[-maxRaw,maxRaw],.0001);plot('rms',file.rms,file.rms.t.length,'RMS · V',[0,maxRms],.01)}
$('all').onclick=()=>file&&setView(file.min,file.max);$('trigger').onclick=()=>setView(-.05,.05);$('zin').onclick=()=>{if(view){let [a,b]=view;setView(a+(b-a)/4,b-(b-a)/4)}};$('zout').onclick=()=>{if(view){let [a,b]=view;setView(a-(b-a)/2,b+(b-a)/2)}};for(let [id,m] of [['left',-.5],['right',.5]])$(id).onclick=()=>{if(view){let [a,b]=view,s=(b-a)*m;setView(a+s,b+s)}};window.addEventListener('resize',draw);setInterval(()=>{if(unlocked){status();clockStatus()}},2500);setInterval(()=>{if(unlocked)diagnostics()},10000);
</script></html>)VOLTWEB";

// ============================================================================
// 15 | APPLICATION STATE, SERIAL & HTTP CONTROL
// ============================================================================
// Original module: VoltScope_S3_V10.ino
// Ρητές δηλώσεις συναρτήσεων πριν από τον κώδικα εφαρμογής.
static pq::ClockStamp archiveClock();
static const char* resetLabel();
static bool webBusy();
static bool resizeHistory(uint32_t seconds);
static void webPoll();
static void writeTask(void*);
static void recordFrame(const pq::Engine&,pq::Frame f);
static void recordEvent(const pq::Event& e);
static bool waitWriter(bool all);
static void archiveStatus();
static void listArchives();
static void download(unsigned id,unsigned long off,unsigned long count);
static void finishArchive(uint8_t reason);
static bool endSession(uint8_t reason);
static void cooperate();
static void menu();
static void printStatus();
static void printHistoryStatus();
static void printHistory(uint32_t offset,uint32_t count);
static void printEvent(unsigned ch,uint8_t kind,uint32_t start,uint32_t end,float extreme,bool open);
static void printEvents();
static void printTrace();
static void execute(int s);
static void twoGroups();
static void validationYield();
static void selfTest();
static void handle(const char* cmd);
static String settingsJson();
static void sendSettings();
static bool numberArg(const char* key,uint32_t& v);
static void webStatus();
static bool archiveName(const String& n);
static int countPartials();
static String diagnosticsJson();
static bool idleFS();
static bool localPost();
static String clockJson();
template<class H> static void route(const char* path,HTTPMethod method,H handler);
static void clockRoutes();
static void startWeb();
void setup();
void loop();

// ============================================================================
// 15.1 | GLOBAL STATE
// ============================================================================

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
// Παρέχει στον archiver τη χρονοσήμανση επεξεργασίας.
static pq::ClockStamp archiveClock(){return clockService.stamp();}
static pq::Frame* historyMemory=nullptr;
static uint32_t rejectedRows=0,writerTimeouts=0;
static int bootPartials=-1;
static esp_reset_reason_t resetReason=ESP_RST_UNKNOWN;
// Μετατρέπει την αιτία επανεκκίνησης σε αναγνώσιμο κείμενο.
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
// Ελέγχει αν είναι ενεργή συνεδρία ή ασύγχρονη εγγραφή.
static bool webBusy(){return running||demoPending||input.active||archive.active||writer.busy.load();}
// Ανακατανέμει τον buffer προϊστορίας και διατηρεί την παλιά μνήμη σε αποτυχία.
static bool resizeHistory(uint32_t seconds){
 size_t bytes=size_t(seconds)*pq::FS*sizeof(pq::Frame);
 auto* p=static_cast<pq::Frame*>(heap_caps_realloc(historyMemory,bytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
 if(!p)return false;
 historyMemory=p;longHistory.bind(p,seconds*pq::FS);engine.longHistory=&longHistory;return true;
}
// Εξυπηρετεί το ρολόι και τον τοπικό HTTP server.
static void webPoll(){clockService.poll();if(webReady)web.handleClient();}


// ============================================================================
// 15.2 | WORKER TASK & ARCHIVE CONTROL
// ============================================================================

// Καταναλώνει τις εντολές της ουράς στο ξεχωριστό task.
static void writeTask(void*){for(;;){if(!writer.consume())delay(1);}}
// Προωθεί κάθε αναλυμένο ζεύγος στη διαχείριση αρχειοθέτησης.
static void recordFrame(const pq::Engine&,pq::Frame f){archive.frame(engine,f,imported?input.origin:0,imported);}
// Προωθεί κάθε συμβάν στην ενεργή ομάδα.
static void recordEvent(const pq::Event& e){archive.event(e);}
// Offline replay/simulation can slow down without altering the recorded sample timestamps.
// This wait is OUTSIDE the analysis observer and is not a real-time acquisition design.
// Περιμένει τον writer κατά την offline επεξεργασία με έλεγχο timeout.
static bool waitWriter(bool all){uint32_t t=millis();while(all?writer.busy.load():(writer.held.load()||writer.pending()>=20)){
 if(millis()-t>120000u){++writerTimeouts;return false;}delay(1);
 }return true;}
// Εμφανίζει μετρητές και κατάσταση αποθήκευσης στο Serial Monitor.
static void archiveStatus(){bool busy=writer.busy.load();Serial.printf("# ARCHIVE enabled=%u mounted=%u active=%u busy=%u groups=%lu committed=%lu errors=%lu missed=%lu overflows=%lu pending=%u highwater=%lu history_skipped=%lu rearms=%lu reason=%u id=%u free=%lu\n",unsigned(archive.enabled),unsigned(disk.mounted),unsigned(archive.active),unsigned(busy),(unsigned long)archive.groups,(unsigned long)writer.committed.load(),(unsigned long)writer.errors.load(),(unsigned long)archive.missed,(unsigned long)archive.overflows,writer.pending(),(unsigned long)writer.highWater.load(),(unsigned long)archive.historySkipped,(unsigned long)archive.rearms,unsigned(writer.lastReason.load()),busy?0:disk.id,(unsigned long)(busy?0:disk.freeBytes()));}
// Παρουσιάζει τα διαθέσιμα αρχεία χωρίς να τα τροποποιεί.
static void listArchives(){
 if(writer.busy.load()){Serial.println("ERR writer_busy");return;}
 if(!disk.mounted){Serial.println("ERR flash_not_mounted");return;}
 File root=LittleFS.open("/");if(!root){Serial.println("ERR list_failed");return;}
 for(File f=root.openNextFile();f;f=root.openNextFile()){if(!f.isDirectory())Serial.printf("%s,%lu\n",f.name(),(unsigned long)f.size());f.close();}
 root.close();Serial.println("# END_FILES");
}
// Εξάγει επιλεγμένο τμήμα αρχείου μέσω της σειριακής σύνδεσης.
static void download(unsigned id,unsigned long off,unsigned long count){
 if(writer.busy.load()){Serial.println("ERR writer_busy");return;}
 char path[32];if(count==0||count>2048||!disk.find(id,path)){Serial.println("ERR download_range_or_file");return;}
 File f=LittleFS.open(path,FILE_READ);if(!f||off>f.size()||count>f.size()-off||!f.seek(off)){Serial.println("ERR download_range");return;}
 uint8_t bytes[2048];if(f.read(bytes,count)!=count){Serial.println("ERR download_read");return;}
 f.close();Serial.printf("DATA %lu %lu\n",off,count);Serial.write(bytes,count);Serial.println();
}
// Ζητά κλείσιμο της ενεργής ομάδας με την καθορισμένη αιτία.
static void finishArchive(uint8_t reason){archive.finish(engine,reason);}
// Ολοκληρώνει την εισαγωγή και περιμένει την τελική εγγραφή.
static bool endSession(uint8_t reason){finishArchive(reason);input.finish();if(!waitWriter(true)){Serial.println("ERR writer_timeout");return false;}return true;}


// ============================================================================
// 15.3 | SERIAL I/O & OFFLINE EXECUTION
// ============================================================================

static char line[128];
static size_t used=0;
static bool overflow=false;
// Επιτρέπει στον offline generator να συνεργάζεται με writer και web server.
static void cooperate(){static uint32_t ticks=0;if(!waitWriter(false)){archive.abort();}if(++ticks%64==0){webPoll();delay(1);}}
// Εμφανίζει τις διαθέσιμες σειριακές εντολές.
static void menu(){
  Serial.println("\nVoltScope S3 v1.5-rc1 -- SYNTHETIC / RECORDED DATA REPLAY");
  Serial.println("0=normal 1=10ms 2=20ms 3=sag 4=swell 5=TELE only");
  Serial.println("6=125s then 10ms gap, 7=125s normal (wrap test)");
  Serial.println("p=PSRAM history status, w=last 1000 stored rows, w OFFSET COUNT=chunk (max 10000)");
  Serial.println("i=begin CSV import, x=finish, q=abort, s=status");
  Serial.println("c=waveform CSV, e=events CSV, h=help (newline required)");
  Serial.println("# RMS event timestamps: right edge of 20 ms window, 10 ms update; V1.3 hysteresis");
  Serial.println("a on/a off=enable/disable archive for NEXT session; f=flash status; l=list files");
  Serial.println("k=clock status (processing UTC, not source event time)");
  Serial.println("wifi ssid NAME / wifi pass PASSWORD (USB only, RAM-only); wifi open; wifi stop");
  Serial.println("j=diagnostics JSON (read-only)");
  Serial.println("v=isolated synthetic self-test, no archive writes (idle only)");
  Serial.println("8=configured demo; 9=repeated outage during recovery");
  Serial.println("t=two independent groups; check free space first");
  Serial.println("d ID OFFSET COUNT=download binary chunk (max 2048), m FORMAT=erase event filesystem");
  Serial.println("CSV: time_us,ch1_V,ch2_V (100 us grid, signed centered values)");
}
// Εμφανίζει βασική κατάσταση και μετρητές της συνεδρίας.
static void printStatus(){
  Serial.printf("# mode=%s active=%u frames=%lu events=%lu dropped=%lu origin_us=%llu\n",
    imported?"REPLAY":"SIMULATION",unsigned(input.active),(unsigned long)engine.n,(unsigned long)engine.ne,(unsigned long)engine.dropped,
    (unsigned long long)(imported?input.origin:0));
}
// Εμφανίζει μέγεθος, δείκτες και κατάσταση του ring.
static void printHistoryStatus(){
  Serial.printf("# HISTORY capacity=%lu count=%lu first=%lu next=%lu frozen=%u bytes=%lu origin_us=%llu\n",
    (unsigned long)longHistory.capacity,(unsigned long)longHistory.count,
    (unsigned long)longHistory.first(),(unsigned long)longHistory.next,
    unsigned(longHistory.frozen),(unsigned long)longHistory.capacity*sizeof(pq::Frame),
    (unsigned long long)(imported?input.origin:0));
}
// Εξάγει επιλεγμένο τμήμα προϊστορίας ως CSV.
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
// Εκτυπώνει μία εγγραφή συμβάντος.
static void printEvent(unsigned ch,uint8_t kind,uint32_t start,uint32_t end,float extreme,bool open){
  Serial.printf("%u,%s,%s,%llu,%llu,%llu,",ch,pq::name(kind),open?"OPEN":"CLOSED",
    (unsigned long long)start*pq::DT_US,(unsigned long long)end*pq::DT_US,(unsigned long long)(end-start)*pq::DT_US);
  if(kind!=pq::GAP)Serial.printf("%.2f",extreme);Serial.println();
}
// Εκτυπώνει την προεπισκόπηση κλειστών και ανοικτών συμβάντων.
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
// Εξάγει τη σύντομη κυματομορφή γύρω από το trigger.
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

// ============================================================================
// 15.4 | SYNTHETIC SCENARIOS
// ============================================================================

// Εκτελεί το επιλεγμένο συνθετικό σενάριο με τις τρέχουσες ρυθμίσεις.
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
// Δοκιμάζει δύο ανεξάρτητες συνθετικές ομάδες και την επανόπλιση.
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

// ============================================================================
// 15.5 | SELF-TEST & COMMAND DISPATCH
// ============================================================================

// Παραχωρεί περιοδικά χρόνο εκτέλεσης κατά τον αυτοέλεγχο.
static void validationYield(){static unsigned count=0;if(++count%64==0)delay(1);}
// Εκτελεί και εμφανίζει τον απομονωμένο έλεγχο μόνο σε αδράνεια.
static void selfTest(){
 if(webBusy()){Serial.println("ERR busy_self_test");return;}
 int64_t start=esp_timer_get_time();
 auto r=pq::validate(validationYield);
 uint64_t elapsed=uint64_t(esp_timer_get_time()-start);
 Serial.printf("# SELFTEST pass=%u allocated=%u crc=%u codec=%u ring=%u normal=%u hysteresis=%u frames=%lu elapsed_us=%llu (CPU only, includes yields)\n",unsigned(r.pass()),unsigned(r.allocated),unsigned(r.crc),unsigned(r.codec),unsigned(r.ring),unsigned(r.normal),unsigned(r.hysteresis),(unsigned long)r.frames,(unsigned long long)elapsed);
}
// Διαβάζει σειριακή εντολή ή γραμμή εισαγόμενου CSV.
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
  // Στοιχεία έμπιστου Wi-Fi μόνο μέσω USB, ποτέ μέσω του ανοικτού AP.
  static String pendingSsid;
  if(strncmp(cmd,"wifi ",5)==0){
   if(webBusy()){Serial.println("ERR busy_wifi");return;}
   if(strncmp(cmd,"wifi ssid ",10)==0){
    String n=cmd+10;if(!n.length()||n.length()>32){pendingSsid="";Serial.println("ERR invalid_ssid");return;}
    pendingSsid=n;Serial.println("OK ssid set; use wifi pass or wifi open");return;
   }
   if(strcmp(cmd,"wifi stop")==0){pendingSsid="";clockService.disconnect();Serial.println("OK wifi stopped");return;}
   if(strncmp(cmd,"wifi pass ",10)==0||strcmp(cmd,"wifi open")==0){
    if(!pendingSsid.length()){Serial.println("ERR set_ssid_first");return;}
    String password=strcmp(cmd,"wifi open")==0?"":cmd+10;
    bool ok=clockService.connect(pendingSsid,password);
    pendingSsid="";password="";
    Serial.println(ok?"OK Wi-Fi requested; NTP automatic":"ERR wifi request rejected");return;
   }
   Serial.println("ERR wifi_command");return;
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

// ============================================================================
// 15.6 | HTTP JSON & DIAGNOSTICS
// ============================================================================

// Μετατρέπει τις ενεργές ρυθμίσεις σε JSON.
static String settingsJson(){return String("{\"pre\":")+settings.pre+",\"post\":"+settings.post+",\"duration\":"+settings.duration+"}";}
// Στέλνει την τρέχουσα ρύθμιση στον browser.
static void sendSettings(){web.send(200,"application/json",String("{\"settings\":")+settingsJson()+"}");}
// Ελέγχει και μετατρέπει αριθμητική παράμετρο HTTP.
static bool numberArg(const char* key,uint32_t& v){
 if(!web.hasArg(key))return false;String a=web.arg(key);if(!a.length()||a.length()>4)return false;
 uint32_t x=0;for(unsigned i=0;i<a.length();++i){char c=a[i];if(c<'0'||c>'9')return false;x=x*10+(c-'0');}v=x;return true;
}
// Επιστρέφει κατάσταση συνεδρίας και αποθήκευσης μέσω HTTP.
// Ελάχιστη κράτηση για πλήρη προϊστορία και recovery, όχι εγγύηση πλήρους ομάδας.
static size_t storageMinimum(){
 return pq::packedMinimum(sizeof(pq::ArchiveHeader)+size_t(settings.pre)*pq::FS*sizeof(pq::Frame)+size_t(pq::RAW_POST+settings.post*pq::FS/pq::STEP)*sizeof(pq::ArchiveRecord)+256*1024);
}
static const char* storageLabel(uint32_t issue){
 switch(issue){case pq::STORE_OK:return "OK";case pq::STORE_NOT_MOUNTED:return "NOT_MOUNTED";case pq::STORE_LOW_SPACE:return "LOW_SPACE";case pq::STORE_QUOTA:return "QUOTA_REACHED";case pq::STORE_SCAN_FAILED:return "SCAN_FAILED";case pq::STORE_NO_ID:return "NO_FREE_ID";case pq::STORE_OPEN_FAILED:return "OPEN_FAILED";case pq::STORE_WRITE_FAILED:return "WRITE_FAILED";case pq::STORE_RENAME_FAILED:return "RENAME_FAILED";case pq::STORE_NOT_FINALIZED:return "NOT_FINALIZED";default:return "UNKNOWN";}
}
static void webStatus(){
 bool busy=webBusy();String j="{\"settings\":";j+=settingsJson();j+=",\"busy\":";j+=busy?"true":"false";j+=",\"mounted\":";j+=disk.mounted?"true":"false";
 j+=",\"free\":";if(busy||!disk.mounted)j+="null";else j+=String((unsigned long)disk.freeBytes());
 j+=",\"total\":";if(busy||!disk.mounted)j+="null";else j+=String((unsigned long)LittleFS.totalBytes());
 j+=",\"quota\":";j+=String(disk.quota.load());
 j+=",\"completedFiles\":";j+=String(busy?-1:disk.completedCount());
 j+=",\"minimumBytes\":";j+=String((unsigned long)storageMinimum());
 j+=",\"storageState\":\"";j+=busy?"BUSY":storageLabel(disk.admission(storageMinimum()));j+="\"";
 j+=",\"storageLast\":\"";j+=storageLabel(disk.lastIssue.load());j+="\"";
 j+=",\"committed\":";j+=String(writer.committed.load());j+=",\"errors\":";j+=String(writer.errors.load());j+=",\"missed\":";j+=String(archive.missed);j+=",\"overflows\":";j+=String(archive.overflows);j+="}";web.send(200,"application/json",j);
}
// Ελέγχει αν το όνομα αντιστοιχεί στην επιτρεπόμενη μορφή αρχείου.
static bool archiveName(const String& n){return pq::storedArchiveName(n.c_str(),false)||pq::storedArchiveName(n.c_str(),true);}
// Μετρά ημιτελή αρχεία όταν το filesystem είναι διαθέσιμο.
static int countPartials(){
 if(!disk.mounted||writer.busy.load())return -1;
 File root=LittleFS.open("/");if(!root)return -1;
 int n=0;for(File f=root.openNextFile();f;f=root.openNextFile()){
  String name=f.name();if(name.startsWith("/"))name.remove(0,1);
  if(!f.isDirectory()&&archiveName(name)&&name.endsWith(".part"))++n;
  f.close();
 }root.close();return n;
}
// Συγκεντρώνει τους διαγνωστικούς μετρητές σε JSON.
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
 j+=",\"storageDenied\":";j+=String(disk.denied.load());
 j+=",\"storageLast\":\"";j+=storageLabel(disk.lastIssue.load());j+="\"";
 j+=",\"lastMinimumBytes\":";j+=String(disk.lastMinimum.load());
 j+=",\"writerErrors\":";j+=String(writer.errors.load());
 j+=",\"missed\":";j+=String(archive.missed);
 j+=",\"overflows\":";j+=String(archive.overflows);
 j+="}";return j;
}
// Απορρίπτει πρόσβαση στη Flash όταν είναι απασχολημένη ή μη διαθέσιμη.
static bool idleFS(){if(webBusy()){web.send(409,"text/plain","Busy: finish the session first");return false;}if(!disk.mounted){web.send(503,"text/plain","LittleFS not mounted");return false;}return true;}
// Ελέγχει την απαιτούμενη κεφαλίδα τοπικών αιτημάτων POST.
static bool localPost(){if(web.header("X-VoltScope")!="1"){web.send(403,"text/plain","Use the local interface");return false;}return true;}

// ============================================================================
// 15.7 | HTTP CLOCK & AP ROUTES
// ============================================================================

// Επιστρέφει ώρα, πηγή και κατάσταση σύνδεσης.
static String clockJson(){
 auto st=clockService.stamp();
 String j="{\"utc\":";
 j+=String((unsigned long)st.seconds);
 j+=",\"source\":";j+=String((unsigned long)pq::stampSource(st.seconds,st.flags));
 j+=",\"lastSync\":";j+=String((unsigned long)clockService.last());
 j+=",\"ntp\":";j+=clockService.ntpRequested()?"true":"false";
 j+=",\"online\":";j+=clockService.online()?"true":"false";
 j+=",\"browserAllowed\":";j+=clockService.browserAllowed()?"true":"false";
 j+=",\"ntpState\":\"";j+=clockService.ntpState();j+="\"}";return j;
}
// Refuse access via the station address; the local AP remains the control plane.
// Καταχωρίζει HTTP handler με περιορισμό στο τοπικό AP.
template<class H> static void route(const char* path,HTTPMethod method,H handler){
 const bool publicPage=strcmp(path,"/")==0;
 web.on(path,method,[handler,publicPage](){
  if(web.client().localIP()!=WiFi.softAPIP()){web.send(403,"text/plain","AP access only");return;}
  if(!publicPage&&web.header("X-VoltScope-Pin")!="12134"){web.send(403,"text/plain","Invalid PIN");return;}
  web.sendHeader("Cache-Control","no-store");handler();
 });
}
// Καταχωρίζει τις διαδρομές HTTP για το ρολόι.
static void clockRoutes(){
 route("/api/clock",HTTP_GET,[]{web.send(200,"application/json",clockJson());});
 route("/api/clock/browser",HTTP_POST,[]{
  if(!localPost())return;
  if(webBusy()){web.send(409,"text/plain","Finish the session first");return;}
  String t=web.arg("utc");if(t.length()!=10){web.send(400,"text/plain","Invalid UTC");return;}
  uint64_t sec=0;for(unsigned i=0;i<t.length();++i){char c=t[i];if(c<'0'||c>'9'){web.send(400,"text/plain","Invalid UTC");return;}sec=sec*10+c-'0';}
  // Η αυτόματη ρύθμιση δεν αντικαθιστά ήδη έγκυρη ώρα, ακόμη και από δεύτερο browser.
  if(web.arg("auto")=="1"&&clockService.stamp().seconds){web.send(200,"application/json",clockJson());return;}
  if(!pq::validUtc(sec)||!clockService.setBrowser(uint32_t(sec))){web.send(409,"text/plain","NTP active or invalid browser time");return;}
  web.send(200,"application/json",clockJson());
 });
 route("/api/clock/stop",HTTP_POST,[]{
  if(!localPost())return;
  if(webBusy()){web.send(409,"text/plain","Finish the session first");return;}
  clockService.disconnect();web.send(200,"application/json",clockJson());
 });
}
// Αρχικοποιεί το τοπικό AP και τις διαδρομές του web server.
static void startWeb(){
 WiFi.persistent(false);WiFi.mode(WIFI_AP);
 if(!WiFi.softAP("VoltScope-S3")){Serial.println("# Web AP failed");return;}
 Serial.println("# Wi-Fi SSID: VoltScope-S3 (open test AP; Web PIN 12134)");Serial.print("# Web URL: http://");Serial.println(WiFi.softAPIP());
 const char* headers[]={"X-VoltScope","X-VoltScope-Pin"};web.collectHeaders(headers,2);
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
  const auto decision=disk.admission(storageMinimum());
  if(decision!=pq::STORE_OK){web.send(507,"text/plain",storageLabel(decision));return;}
  demoPending=true;web.send(202,"application/json","{\"queued\":true}");
 });
 // Προαιρετικό όριο πλήθους. 0 = κανένα όριο. Πάντα χωρίς αυτόματη διαγραφή.
 route("/api/storage/quota",HTTP_POST,[]{
  if(!localPost()||!idleFS())return;
  uint32_t q=0;if(!numberArg("quota",q)||q>pq::STORE_MAX_QUOTA){web.send(400,"text/plain","Invalid quota");return;}
  if(!prefsReady||prefs.putUInt("filequota",q)!=sizeof(uint32_t)){web.send(500,"text/plain","Quota not saved");return;}
  disk.quota.store(q);web.send(200,"application/json",String("{\"quota\":")+q+"}");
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
 // Διαγραφή ενός ρητά επιλεγμένου αρχείου. Καμία αυτόματη διαγραφή ή format.
 route("/api/file/delete",HTTP_POST,[]{
  if(!localPost()||!idleFS())return;
  const String n=web.arg("name"),expected=web.arg("bytes");
  if(web.arg("confirm")!="DELETE"||!archiveName(n)||!expected.length()||expected.length()>8){web.send(400,"text/plain","Invalid deletion request");return;}
  uint32_t bytes=0;
  for(unsigned i=0;i<expected.length();++i){char c=expected[i];if(c<'0'||c>'9'){web.send(400,"text/plain","Invalid size");return;}bytes=bytes*10+uint32_t(c-'0');}
  const String path=String("/")+n;
  File f=LittleFS.open(path,FILE_READ);
  if(!f){web.send(404,"text/plain","File not found");return;}
  bool match=!f.isDirectory()&&f.size()==bytes;f.close();
  if(!match){web.send(409,"text/plain","File changed: refresh list");return;}
  if(!LittleFS.remove(path)){web.send(500,"text/plain","Delete failed");return;}
  web.send(200,"application/json","{\"deleted\":true}");
 });
 clockRoutes();
 web.onNotFound([]{web.send(404,"text/plain","Not found");});web.begin();webReady=true;
}

// ============================================================================
// 15.8 | ARDUINO ENTRY POINTS
// ============================================================================

// Αρχικοποιεί μία φορά ρυθμίσεις, μνήμη, filesystem, writer και web.
void setup(){
  Serial.begin(115200);delay(1200);resetReason=esp_reset_reason();
  prefsReady=prefs.begin("voltscope",false);
  pq::Settings loaded;
  if(prefsReady&&prefs.getBytesLength("config")==sizeof loaded&&prefs.getBytes("config",&loaded,sizeof loaded)==sizeof loaded&&loaded.valid())settings=loaded;
  if(!resizeHistory(settings.pre))Serial.println("# WARNING: PSRAM allocation failed; basic analysis remains available.");
  archive.quietFrames=settings.post*pq::FS;
  engine.observer=recordFrame;engine.eventObserver=recordEvent;
  if(!disk.mount())Serial.println("# LittleFS not mounted; no automatic formatting. Use m FORMAT only to initialize/erase.");
  if(prefsReady){uint32_t q=prefs.getUInt("filequota",0);if(q<=pq::STORE_MAX_QUOTA)disk.quota.store(q);}
  bootPartials=countPartials();Serial.println(diagnosticsJson());
  if(xTaskCreatePinnedToCore(writeTask,"archive_writer",12288,nullptr,1,&writerTask,0)!=pdPASS){writerTask=nullptr;Serial.println("# WARNING: writer task failed");}
  clockService.begin();archive.clockStamp=archiveClock;
  startWeb();menu();printHistoryStatus();archiveStatus();Serial.println("# Ready; select a scenario or import CSV.");
}
// Εξυπηρετεί HTTP, συνθετικά demo και τη σειριακή είσοδο.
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
