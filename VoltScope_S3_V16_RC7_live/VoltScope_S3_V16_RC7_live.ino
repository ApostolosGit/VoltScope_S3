// VoltScope S3 V1.6-rc7-live — LIVE ADC INTEGRATION (2 × ZMPT101B, ADC1 continuous DMA)
// Ενοποιημένη έκδοση του commit 85a62fb.
// Synthetic / CSV analysis, or live ADC acquisition after "live on". Live is OFF by default and never starts unless enabled (NVS key "live").
// Το partitions.csv παραμένει δίπλα στο .ino (δεν είναι C++ header).
// PQE09LE / PQZ09LE only; 30/30/300 defaults retained.
// RC7: software-only continuous synthetic preview (never archived). Live ADC: section 15.1c.
// The preview is never archived and does not change NVS or calibration.

// === READ-ONLY SOFTWARE REVIEW — RC7 LIVE (NOTES ONLY) ===
// Επαληθευμένες παρατηρήσεις στατικού ελέγχου — όχι υλοποιημένες διορθώσεις.
// Οι αριθμοί γραμμών αναφέρονται στο αρχικό RC7 live (2344 γραμμές),
// Git blob 7d4565df091e944d6dd92f0b28785a1a96235e40, πριν από τα σχόλια.
//
// [HIGH / CONFIRMED] L1197, L1214–1218: Ο parser δεν ελέγχει αύξουσα σειρά
//   των RMS indices, ενώ η δυαδική αναζήτηση του γραφήματος προϋποθέτει
//   ταξινομημένους χρόνους. Τα νόμιμα κενά δεν πρέπει να θεωρούνται σφάλμα.
// [MEDIUM / CONFIRMED] L94, L195, L1198: Λείπει έλεγχος channel/type των events.
//   Το μοντέλο περιέχει kinds 1–5 και προβλέπει channel 0 για discontinuity.
// [HIGH / CONFIRMED] L2154–2160, L2193–2197: Ανοικτό Wi-Fi AP και σταθερό PIN.
//   Υπάρχει περιορισμός πρόσβασης μέσω AP και έλεγχος PIN στις μη δημόσιες routes.
//   Η επάρκεια της ασφάλειας εξαρτάται από το περιβάλλον χρήσης.
// [MEDIUM / OPTIMIZATION] L1164–1189: Η αποσυμπίεση κρατά τα decoded blocks
//   και δημιουργεί δεύτερο contiguous buffer. Υπάρχει ήδη όριο 32 MiB expansion
//   και 16 MiB stored input στον parser. Μέτρηση peak browser memory πριν από αλλαγή.
// [LOW / OPTIMIZATION] L1141: Η CRC32 εκτελεί 8 bitwise βήματα ανά byte.
//   Table-driven CRC32: πιθανή επιτάχυνση, προς benchmark και έλεγχο συμβατότητας.
// [MEDIUM / OPTIMIZATION] L830–843, L2078–2085: Το idle status σαρώνει αρχεία
//   μέσω completedCount(); admission() μπορεί να το επαναλάβει με ενεργό quota
//   και επαρκή χώρο. Caching μόνο με ορθή ακύρωση και μετά από μέτρηση κόστους.
// [MEDIUM / OPTIMIZATION] L1025–1033: Πλήρες arrayBuffer και Response clone.
//   Αξιολόγηση peak memory, ιδίως σε μεγάλα αρχεία· streaming μόνο εφόσον
//   διατηρούνται οι εγγυήσεις timeout, single-flight και ανεξάρτητης ανάγνωσης.
//
// Η επαλήθευση των 7 σημείων έγινε με ανάγνωση του πραγματικού πηγαίου κώδικα.
// Οι 4 προτάσεις απόδοσης δεν αποτελούν μετρημένα bottlenecks ή memory leaks.
// Δεν επαναλήφθηκαν εδώ οι προηγούμενες runtime δοκιμές parser.
// Πλήρης μεταγλώττιση του RC7 live και φυσικές δοκιμές: δεν επαληθεύτηκαν εδώ.
// Καμία παρατήρηση δεν αποτελεί έγκριση αλλαγής προδιαγραφών ή λειτουργικότητας.
// === END READ-ONLY SOFTWARE REVIEW ===

// ============================================================================
// 01 | ARDUINO / ESP32 & STANDARD LIBRARIES
// ============================================================================
#include <Arduino.h>
#include <atomic>
#include <ctype.h>
#include <errno.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_continuous.h>
#include <esp_heap_caps.h>
#include <esp_sntp.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <limits.h>
#include <LittleFS.h>
#include <math.h>
#include <cmath>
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
  uint32_t capacity=0, head=0, count=0; uint64_t next=0;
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
  uint64_t first() const {return next-count;}
  // Διαβάζει ζεύγος σε σχετική θέση μέσα στον ring.
  bool copy(uint32_t offset,Frame* out,uint32_t length) const {
    if(!capacity||offset>count||length>count-offset)return false;
    if(!length)return true;
    const uint32_t pos=(head+capacity-count+offset)%capacity;
    const uint32_t first=length<capacity-pos?length:capacity-pos;
    memcpy(out,data+pos,size_t(first)*sizeof(Frame));
    if(length>first)memcpy(out+first,data,size_t(length-first)*sizeof(Frame));
    return true;
  }
  bool get(uint32_t offset,Frame& out) const {
    if(offset>=count||!capacity)return false;
    uint32_t oldest=(head+capacity-count)%capacity;
    out=data[(oldest+offset)%capacity];return true;
  }
};
struct Event { uint8_t ch, kind; uint64_t start,end; float extreme; };
enum Kind : uint8_t { GAP=1,SAG=2,SWELL=3,RMS_LOSS=4,DISC=5 };
// Τιμή-φρουρός για δείγμα που χάθηκε στην είσοδο. Δεν παράγεται ποτέ από μέτρηση.
constexpr int16_t INVALID_SAMPLE=INT16_MIN;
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
inline const char* name(uint8_t k) { switch(k){case GAP:return "GAP";case SAG:return "SAG";case SWELL:return "SWELL";case RMS_LOSS:return "RMS_LOSS";case DISC:return "DISC";default:return "NORMAL";} }
struct Channel {
  int32_t ring[WIN]{}; int64_t sum=0; uint32_t pos=0, count=0;
  uint64_t gapStart=0,rmsStart=0; bool low=false, gapQualified=false;
  uint8_t state=0; float extreme=0,rms=0;
};
struct Engine {
  LongHistory* longHistory=nullptr;
  void (*observer)(const Engine&,Frame)=nullptr;
  void (*eventObserver)(const Event&)=nullptr;
  Channel c[2]{}; Event events[64]{}; uint64_t n=0, dropped=0; uint32_t ne=0;
  Frame history[PRE]{}; Frame trace[PRE+POST]{};
  uint32_t traceN=0; uint64_t traceFirst=0, triggerAt=0; bool triggered=false;
  // Επαναφέρει την κατάσταση του συγκεκριμένου αντικειμένου για νέα χρήση.
  void reset(){
    LongHistory* saved=longHistory; auto callback=observer; auto eventCallback=eventObserver;
    this->~Engine(); new (this) Engine();
    longHistory=saved; observer=callback; eventObserver=eventCallback;
    if(saved)saved->clear();
  }
  // Προωθεί εγγραφή ή δεδομένα προς τον επόμενο προορισμό.
  void emit(uint8_t ch,uint8_t kind,uint64_t start,uint64_t end,float extreme){
    Event ev{ch,kind,start,end,extreme};
    if(ne<64) events[ne++]=ev; else ++dropped;
    if(eventObserver)eventObserver(ev);
  }
  // Ενεργοποιεί το trigger μία φορά και διατηρεί την προϊστορία.
  void trigger(){
    if(triggered)return;
    triggered=true; triggerAt=n; traceN=0;
    if(longHistory)longHistory->freeze();
    uint32_t have=n<PRE?uint32_t(n):PRE; traceFirst=n-have;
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
      uint64_t stamp=n+1; // right edge of RMS window, exclusive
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
  // Δείγμα που χάθηκε στην είσοδο: προχωρά ο χρόνος, χωρίς ανάλυση και χωρίς επινοημένες μετρήσεις.
  void feedInvalid(){
    const Frame f{INVALID_SAMPLE,INVALID_SAMPLE};
    if(triggered && n-triggerAt<POST && traceN<PRE+POST)trace[traceN++]=f;
    history[n%PRE]=f;
    if(longHistory)longHistory->push(f);
    ++n;
    if(observer)observer(*this,f);
  }
  // Ασυνέχεια εισόδου: κλείνει ανοικτές καταστάσεις, σημαίνει το κενό (DISC) και διατηρεί την αντιστοιχία χρόνου.
  // Δεν ενεργοποιεί trigger.
  void discontinuity(uint32_t lost){
    if(!lost)return;
    for(uint8_t j=0;j<2;++j){Channel& x=c[j];
      if(x.gapQualified)emit(j+1,GAP,x.gapStart,n,0);
      if(x.state)emit(j+1,x.state,x.rmsStart,n-n%STEP,x.extreme);
      x=Channel();
    }
    emit(0,DISC,n,n+lost,0);
    for(uint32_t i=0;i<lost;++i)feedInvalid();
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
// 02b | SOFTWARE-ONLY CONTINUOUS PREVIEW
// ============================================================================
namespace pq {
// This source generates fictitious values internally; it has no hardware input.
struct SoftwarePreview {
 static constexpr uint32_t MAX_BATCH=256;
 bool active=false;
 uint64_t startUs=0,session=0;
 int16_t table[WIN]{};
 void (*savedFrame)(const Engine&,Frame)=nullptr;
 void (*savedEvent)(const Event&)=nullptr;
 bool start(Engine& e,uint64_t now){
  if(active||session==UINT64_MAX)return false;
  for(uint32_t i=0;i<WIN;++i)table[i]=int16_t(lround(2300*sqrt(2.0)*sin(6.283185307179586*i/WIN)));
  savedFrame=e.observer;savedEvent=e.eventObserver;
  e.reset();e.observer=nullptr;e.eventObserver=nullptr;
  startUs=now;++session;active=true;return true;
 }
 void stop(Engine& e){
  if(!active)return;
  e.observer=savedFrame;e.eventObserver=savedEvent;
  savedFrame=nullptr;savedEvent=nullptr;active=false;
 }
 uint64_t due(uint64_t now)const{return active&&now>=startUs?(now-startUs)/DT_US:0;}
 uint64_t lag(const Engine& e,uint64_t now)const{const auto n=due(now);return n>e.n?n-e.n:0;}
 uint32_t advance(Engine& e,uint64_t now){
  if(!active)return 0;
  const uint64_t pending=lag(e,now);
  const uint32_t count=pending>MAX_BATCH?MAX_BATCH:uint32_t(pending);
  for(uint32_t i=0;i<count;++i){const auto phase=e.n%WIN;e.feed({table[phase],table[(phase+WIN/4)%WIN]});}
  return count;
 }
};
}

// ============================================================================
// 03 | CSV REPLAY & INPUT VALIDATION
// ============================================================================
// Original module: importer.h

namespace pq {
// CSV from an existing recording. Uniform time grid, centered signed values.
// This layer never controls a physical acquisition device.
struct ReplayCalibration {
  double gain=1.0, offset=0.0;
  bool set(double g,double o){
    if(!std::isfinite(g)||!std::isfinite(o)||g<=0||g>100||fabs(o)>3276.7)return false;
    gain=g;offset=o;return true;
  }
  bool convert(double v,int16_t& result)const{
    const double corrected=v*gain+offset;
    if(!std::isfinite(corrected)||corrected< -3276.7||corrected>3276.7)return false;
    result=int16_t(lround(corrected*10.0));return true;
  }
  bool identity()const{return gain==1.0&&offset==0.0;}
};
constexpr uint32_t CAL_SCHEMA=1;
struct CalProfile {
 uint32_t schema=CAL_SCHEMA, reserved=0;
 uint64_t revision=1;
 ReplayCalibration channels[2]{};
 bool valid()const{
  if(schema!=CAL_SCHEMA||reserved||!revision)return false;
  for(const auto& c:channels){ReplayCalibration check;if(!check.set(c.gain,c.offset))return false;}
  return true;
 }
 bool next(unsigned ch,double gain,double offset){
  if(!valid()||revision==UINT64_MAX||ch>=2||!channels[ch].set(gain,offset))return false;
  ++revision;return true;
 }
 bool resetNext(){if(!valid()||revision==UINT64_MAX)return false;channels[0]={};channels[1]={};++revision;return true;}
};
static_assert(sizeof(double)==8 && sizeof(CalProfile)==48,"calibration layout");
struct Importer {
  Engine& e;
  CalProfile profile{}, sessionProfile{};
  bool setCal(unsigned ch,double gain,double offset){return !active&&profile.next(ch,gain,offset);}
  bool resetCal(){return !active&&profile.resetNext();}
  bool calibrated()const{return !sessionProfile.channels[0].identity()||!sessionProfile.channels[1].identity();}
  uint64_t origin=0;
  bool active=false, hasOrigin=false;
  // Συνδέει τον CSV importer με τον πυρήνα ανάλυσης.
  explicit Importer(Engine& engine):e(engine){}
  // Αρχικοποιεί τη συγκεκριμένη συνεδρία ή υπηρεσία.
  void begin(){e.reset();origin=0;hasOrigin=false;sessionProfile=profile;active=true;}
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
  static bool signalField(const char*& p,double& value,bool last){
    // Reject blank fields and non-finite/out-of-range values before rounding.
    if(!*p||isspace(static_cast<unsigned char>(*p)))return false;
    errno=0;char* q=nullptr;double v=strtod(p,&q);
    if(errno==ERANGE||q==p||!std::isfinite(v)||v< -3276.7||v>3276.7)return false;
    if(last?*q!='\0':*q!=',')return false;
    value=v;p=last?q:q+1;return true;
  }
  // Ελέγχει μία γραμμή CSV και την αποδέχεται μόνο στο σωστό χρονικό πλέγμα.
  const char* row(const char* line){
    if(!active)return "not_importing";
    if(e.n>=UINT64_MAX/DT_US)return "frame_limit";
    const char* p=line;uint64_t t;Frame f;double a,b;
    if(!timeField(p,t)||!signalField(p,a,false)||!signalField(p,b,true))return "bad_csv";
    if(!sessionProfile.channels[0].convert(a,f.a)||!sessionProfile.channels[1].convert(b,f.b))return "calibration_range";
    if(hasOrigin){uint64_t rel=uint64_t(e.n)*DT_US;
      if(origin>UINT64_MAX-rel||t!=origin+rel)return "timestamp_expected_100us_grid";
    }else{origin=t;hasOrigin=true;}
    e.feed(f);return nullptr;
  }
};
}

// ============================================================================
// 04 | BINARY ARCHIVE FORMAT & SINK
// ============================================================================
// Original module: archive.h
namespace pq {
// Portable binary format, little endian. All times are relative sample indices.
// PQE09LE: explicit padding/reserved fields, all indices and record payloads uint64_t.
// Header: 96 bytes. Record: 32 bytes. Native little endian IEEE754 (ESP32-S3).
struct ArchiveHeader {
 char magic[8]; uint32_t fs,flags; uint64_t first,count,trigger,origin,calRevision;
 double gain1,offset1,gain2,offset2; uint32_t reserved,calSchema;
};
struct ArchiveRecord {
 uint8_t type,ch,kind,flags; uint32_t reserved=0; uint64_t index,arg,value;
 constexpr ArchiveRecord(uint8_t t=0,uint8_t c=0,uint8_t k=0,uint8_t f=0,uint64_t i=0,uint64_t a=0,uint64_t v=0):type(t),ch(c),kind(k),flags(f),index(i),arg(a),value(v){}
};
static_assert(sizeof(ArchiveHeader)==96 && offsetof(ArchiveHeader,first)==16 && offsetof(ArchiveHeader,gain1)==56 && offsetof(ArchiveHeader,reserved)==88,"PQE09 header layout");
static_assert(sizeof(ArchiveRecord)==32 && offsetof(ArchiveRecord,index)==8 && offsetof(ArchiveRecord,value)==24,"PQE09 record layout");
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
  static constexpr uint32_t table[16]={0x00000000u,0x1db71064u,0x3b6e20c8u,0x26d930acu,0x76dc4190u,0x6b6b51f4u,0x4db26158u,0x5005713cu,0xedb88320u,0xf00f9344u,0xd6d6a3e8u,0xcb61b38cu,0x9b64c2b0u,0x86d3d2d4u,0xa00ae278u,0xbdbdf21cu};
  while(n--){state^=*p++;state=(state>>4)^table[state&15u];state=(state>>4)^table[state&15u];}
 }
 // Επιστρέφει το τελικό CRC32.
 uint32_t value()const{return state^0xffffffffu;}
};
struct CalBlob {
 CalProfile profile; uint32_t crc=0,reserved=0;
 static CalBlob encode(const CalProfile& p){CalBlob b{};b.profile=p;Crc32 c;c.update(&b.profile,sizeof b.profile);b.crc=c.value();return b;}
 bool valid()const{if(reserved||!profile.valid())return false;Crc32 c;c.update(&profile,sizeof profile);return crc==c.value();}
};
static_assert(sizeof(CalBlob)==56 && offsetof(CalBlob,crc)==48,"NVS profile layout");
constexpr uint32_t CRC_FLAG=8u, HYSTERESIS_FLAG=16u, LIVE_FLAG=32u, REPLAY_CAL_FLAG=64u;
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
  if(!ok)return false;
  if(!used)return true;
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
  static const char magic[8]={'P','Q','Z','0','9','L','E','\0'};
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
// PQE09LE flags bit 0 is replay; reserved stores processing UTC seconds.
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
// Single writer per counter; readers may be on the other task. All atomics are 32-bit.
// Sequential consistency avoids torn snapshots without requiring 64-bit libatomic.
class Counter64 {
 std::atomic<uint32_t> seq{0},lo{0},hi{0};
public:
 uint64_t load()const{for(;;){uint32_t a=seq.load();if(a&1u)continue;
   uint32_t l=lo.load(),h=hi.load();if(a==seq.load())return (uint64_t(h)<<32)|l;}}
 void store(uint64_t v){seq.fetch_add(1);lo.store(uint32_t(v));hi.store(uint32_t(v>>32));seq.fetch_add(1);}
 void operator=(uint64_t v){store(v);}
 void operator+=(uint64_t v){store(load()+v);}
 void operator++(){*this+=1;}
};
class AsyncWriter {
public:
 static constexpr unsigned Q=32, B=64;
 enum Op:uint8_t { BEGIN, DATA, FLUSH, END };
 struct Item { Op op; bool valid; uint16_t n; uint8_t reason; size_t minimum; ArchiveHeader header; LongHistory snapshot; ArchiveRecord data[B]; };
 // Συνδέει την ασύγχρονη ουρά με το αντικείμενο αποθήκευσης.
 explicit AsyncWriter(ArchiveSink& s):sink(s){}
 std::atomic<bool> busy{false}, held{false}, ioFailed{false};
 Counter64 committed,errors; std::atomic<uint32_t> lastReason{0}, highWater{0};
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
     if(!p.snapshot.copy(off,tmp,n)){ok=false;break;}
     if(ok)ok=writeChecked(tmp,n*sizeof(Frame));
     off+=n;
    }
    // All reads from PSRAM snapshot finished, regardless of I/O result.
    held.store(false,std::memory_order_release);if(ok)sink.flush();break;
   }
   case DATA: if(ok){
    // END must be last. CRC covers header, prehistory, all records and first 24 bytes of footer.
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
 AsyncWriter& writer; bool enabled=false,attempted=false,quiet=false,failed=false;
 std::atomic<bool> active{false};
 uint64_t trigger=0,quietSince=0,records=0,resumes=0;
 Counter64 groups,missed,overflows,rearms,historySkipped;
 uint8_t reason=0; ArchiveRecord block[AsyncWriter::B]{}; uint16_t fill=0; uint64_t groupEventCount=0;
 uint32_t quietFrames=30*FS; // set from validated settings between sessions
 uint32_t extraFlags=0; // session flags
 CalProfile replayProfile{}; // immutable while CSV session runs
 ClockStamp (*clockStamp)()=nullptr;
 // Συνδέει τη διαχείριση ανεξάρτητων ομάδων με τον async writer.
 explicit MultiArchive(AsyncWriter& w):writer(w){}
 // Επαναφέρει την κατάσταση του συγκεκριμένου αντικειμένου για νέα χρήση.
 void reset(){active=false;attempted=quiet=failed=false;trigger=quietSince=records=resumes=0;groups=0;missed=0;overflows=0;rearms=0;historySkipped=0;fill=0;reason=0;groupEventCount=0;}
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
 bool add(ArchiveRecord r){if(!active)return false;block[fill++]=r;++records;return fill<AsyncWriter::B||drain();}
 // Προσθέτει ένα ανιχνευμένο συμβάν στην ενεργή ομάδα.
 void event(const Event& ev){if(active){++groupEventCount;add({REC_EVENT,ev.ch,ev.kind,0,ev.start,ev.end,uint32_t(lround(ev.extreme*10))});}}
 // Αρχίζει νέα ομάδα και ελέγχει την προϊστορία και τον διαθέσιμο χώρο.
 void start(Engine& e,uint64_t origin,bool replay){
  attempted=true;trigger=e.triggerAt;groupEventCount=0;records=0;fill=0;failed=false;quiet=false;reason=0;
  const auto* h=e.longHistory;
  if(!h||!h->capacity||!h->frozen||h->next!=trigger){++missed;failed=true;return;}
  size_t need=sizeof(ArchiveHeader)+size_t(h->count)*sizeof(Frame)+size_t(RAW_POST+quietFrames/STEP)*sizeof(ArchiveRecord)+256*1024;
  const CalProfile& cal=replayProfile;
  const bool corrected=replay&&(!cal.channels[0].identity()||!cal.channels[1].identity());
  if(replay&&!cal.valid()){++missed;failed=true;return;}
  ArchiveHeader header={{'P','Q','E','0','9','L','E','\0'},FS,(replay?1u:0u)|CRC_FLAG|HYSTERESIS_FLAG|(extraFlags&~REPLAY_CAL_FLAG)|(corrected?REPLAY_CAL_FLAG:0u),h->first(),h->count,trigger,origin,replay?cal.revision:0,
    replay?cal.channels[0].gain:1.0,replay?cal.channels[0].offset:0.0,replay?cal.channels[1].gain:1.0,replay?cal.channels[1].offset:0.0,0,CAL_SCHEMA};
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
  if(active){uint64_t i=e.n-1;
   if(i-trigger<RAW_POST)add({REC_RAW,0,0,0,i,packed(uint16_t(f.a),uint16_t(f.b)),0});
   if(active&&f.a!=INVALID_SAMPLE&&f.b!=INVALID_SAMPLE&&e.c[0].count==WIN&&e.c[1].count==WIN&&e.n%STEP==0){const Channel& a=e.c[0];const Channel& b=e.c[1];
    add({REC_RMS,a.state,b.state,uint8_t((a.gapQualified?1:0)|(b.gapQualified?2:0)),e.n,packed(uint16_t(lround(a.rms*10)),uint16_t(lround(b.rms*10))),0});}
   if(active&&e.n%(5*FS)==0&&drain()&&!writer.flush()){++overflows;abort();}
  }
  resume(e);
  const bool abnormal=f.a==INVALID_SAMPLE||f.b==INVALID_SAMPLE||e.c[0].count<WIN||e.c[1].count<WIN||e.c[0].state||e.c[1].state||e.c[0].gapQualified||e.c[1].gapQualified;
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
 uint64_t estimatedBytes() const {return sizeof(ArchiveHeader)+uint64_t(pre)*FS*sizeof(Frame)+uint64_t(RAW_POST+uint64_t(post+duration)*FS/STEP+1)*sizeof(ArchiveRecord);}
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
<html lang="el"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>VoltScope S3 V1.6-rc7-live</title>
<style>
:root{color-scheme:dark;--bg:#101820;--panel:#19252f;--line:#354956;--txt:#e8f0f3;--muted:#a9bcc8;--blue:#69b8ff;--orange:#ffc06d}*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font:15px system-ui,sans-serif}main{max-width:1080px;margin:auto;padding:20px}h1{font-size:26px;margin:0}h2{font-size:18px;margin:0 0 14px}small,.muted{color:var(--muted)}section{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:18px;margin:16px 0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:16px}label{display:block;margin:10px 0}input[type=range]{width:100%;accent-color:var(--blue)}output{float:right;font-weight:600}button,select,input[type=file]{font:inherit;color:var(--txt);background:#263b49;border:1px solid #486376;padding:9px 12px;border-radius:7px;max-width:100%}button{cursor:pointer;margin:4px 4px 4px 0}button:disabled{opacity:.5;cursor:default}a{color:var(--blue)}.metric{font-size:24px;font-weight:650}canvas{width:100%;height:280px;background:#111b23;border:1px solid var(--line);border-radius:8px;display:block;margin-top:8px;touch-action:pan-y}.legend{display:flex;gap:18px;flex-wrap:wrap;margin:8px 0}.blue{color:var(--blue)}.orange{color:var(--orange)}.scroll{overflow:auto}table{width:100%;border-collapse:collapse;font-size:13px;text-align:left}td,th{padding:9px;border-bottom:1px solid var(--line);white-space:nowrap}#message{min-height:1.6em;white-space:pre-wrap}#events tr{cursor:pointer}#events tr:hover{background:#304350}header{border-bottom:1px solid var(--line);padding-bottom:14px}.controls{display:flex;align-items:center;gap:6px;flex-wrap:wrap}.number{font-variant-numeric:tabular-nums} @media(max-width:600px){main{padding:12px}section{padding:12px}canvas{height:235px}}
input[type=number]{max-width:100%;width:100%;font:inherit;padding:8px;background:#263b49;color:var(--txt);border:1px solid var(--line);border-radius:6px}#meta{overflow-wrap:anywhere}#connection{color:var(--muted)}#connection[data-offline="1"]{color:var(--orange)}#heapTrend,#psramTrend{height:180px}@media(max-width:600px){.grid{grid-template-columns:repeat(auto-fit,minmax(min(100%,210px),1fr))}}
</style><section id="pinPanel" style="max-width:420px;margin:32px auto"><h2>VoltScope S3 · PIN</h2><p class="muted">Τοπική δοκιμαστική πρόσβαση.</p><form id="pinForm"><label>PIN <input id="pinInput" type="password" inputmode="numeric" maxlength="5" autocomplete="off" required></label><button type="submit">Είσοδος</button></form><p id="pinMessage" role="status"></p></section><main id="app" hidden><header><h1>VoltScope S3 <small>V1.6-rc7-live</small></h1><p class="muted">Dual-channel archive analyzer · Live ZMPT101B / USB replay / synthetic</p><div id="connection" role="status">Σύνδεση…</div><div id="status" aria-live="polite">Σύνδεση…</div></header>
<section><h2>Αξιοπιστία και διαγνωστικά</h2><p class="muted">Μετρητές από την εκκίνηση ή τη συνεδρία. Τα .part διατηρούνται και δεν επιδιορθώνονται αυτόματα.</p><div id="diagnostics" class="scroll">—</div><button id="diagRefresh">Ανανέωση διαγνωστικών</button><p id="memState" class="muted">Ιστορικό RAM / PSRAM: έως 360 μετρήσεις ανά 10 s, μόνο στη μνήμη του browser.</p><div class="legend"><span class="blue">● Ελεύθερη</span><span class="orange">● Μεγαλύτερο block</span></div><canvas id="heapTrend" aria-label="Ιστορικό Heap"></canvas><canvas id="psramTrend" aria-label="Ιστορικό PSRAM"></canvas></section>
<section><h2>Ρολόι συστήματος · RTC / NTP</h2><div class="grid"><div><small>Ώρα Ελλάδας</small><div class="metric" id="clockLocal">—</div></div><div><small>UTC / τελευταία ρύθμιση</small><div id="clockUtc">—</div><div class="muted" id="clockSync">—</div></div></div><p id="clockState" class="muted">Μη συγχρονισμένο</p><p class="muted">Αυτόματος συγχρονισμός από τη συσκευή που ανοίγει τη σελίδα, όταν η ώρα είναι άγνωστη. Το NTP έχει προτεραιότητα όσο εκτελείται προσπάθεια συγχρονισμού. Αν δεν απαντήσει, επιτρέπεται η ώρα του browser.</p><button id="clockBrowser">Χειροκίνητος συγχρονισμός από browser</button><details><summary>Προαιρετικό NTP μέσω Wi-Fi</summary><p class="muted">Για σύνδεση σε έμπιστο Wi-Fi δώσε SSID και κωδικό μόνο μέσω USB Serial Monitor. Ο κωδικός δεν μεταφέρεται μέσω του ανοικτού AP και δεν αποθηκεύεται για επόμενη εκκίνηση. Το NTP ξεκινά αυτόματα όταν συνδεθεί το STA. Η σύνδεση μπορεί να αλλάξει το κανάλι του AP.</p><button id="clockStop">Διακοπή NTP / STA</button></details><div id="clockMessage" role="status"></div><p class="muted">Η ώρα των αρχείων είναι ώρα επεξεργασίας στο trigger, όχι η ημερομηνία του αρχικού ηλεκτρικού συμβάντος. Ο σχετικός χρόνος των δειγμάτων παραμένει ανεξάρτητος.</p></section>
<section><h2>Συνεχής συνθετική προεπισκόπηση</h2><p class="muted">Μόνο δεδομένα που παράγονται από το λογισμικό: δεν διαβάζει ADC και δεν αποθηκεύεται. Το ζωντανό ADC είναι στην ενότητα «Live ADC».</p><div class="controls"><button id="previewStart" disabled>Έναρξη προεπισκόπησης</button><button id="previewStop" disabled>Διακοπή</button></div><p id="previewMessage" role="status">—</p><p id="previewState" class="muted">Εκτός σύνδεσης</p><div class="grid"><div><small>CH1 · εικονικό RMS</small><div class="metric" id="previewRms1">—</div></div><div><small>CH2 · εικονικό RMS</small><div class="metric" id="previewRms2">—</div></div></div><canvas id="previewTrend" aria-label="Ιστορικό συνθετικού RMS"></canvas><p class="muted">Δειγματοληψία γραφήματος ανά ενημέρωση HTTP, όχι ανά δείγμα. Η καθυστέρηση αφορά μόνο την προσομοίωση.</p></section>
<section><h2>Βαθμονόμηση CSV replay</h2><p class="muted">Αφορά μόνο CSV replay. Το live ADC έχει δική του βαθμονόμηση (ενότητα «Live ADC»).</p><p id="calState" role="status">—</p><form id="csvCalForm"><div class="grid"><label>CH1 gain <input id="g1" type="number" min="0" max="100" step="any" required></label><label>CH1 offset <input id="o1" type="number" min="-3276.7" max="3276.7" step="any" required></label><label>CH2 gain <input id="g2" type="number" min="0" max="100" step="any" required></label><label>CH2 offset <input id="o2" type="number" min="-3276.7" max="3276.7" step="any" required></label></div><button id="csvCalSave" type="submit" disabled>Αποθήκευση στη NVS</button><button id="csvCalReset" type="button" disabled>Προεπιλογές CSV</button><button id="csvCalReload" type="button">Ανάγνωση προφίλ</button></form><p class="muted">Μόνο δεδομένα CSV. Οι αλλαγές εφαρμόζονται στην επόμενη συνεδρία και αποθηκεύονται ως ενιαίο προφίλ με νέα revision.</p><div id="csvCalMessage" role="status"></div></section>
<section><h2>Live ADC · ZMPT101B</h2><div id="lvState" class="muted">—</div>
<div class="scroll"><table><thead><tr><th>CH</th><th>RMS (V)</th><th>RMS μ.ό. (V)</th><th>Bias (mV)</th><th>Gain (V/mV)</th><th>Swing (mV)</th><th>Clip</th></tr></thead><tbody id="lvRows"></tbody></table></div>
<div class="grid"><label>Αναφορά CH1 (V RMS, πολύμετρο) <input id="lvRef1" type="number" min="50" max="400" step="0.1"></label><label>Αναφορά CH2 (V RMS, πολύμετρο) <input id="lvRef2" type="number" min="50" max="400" step="0.1"></label></div>
<div class="controls"><button id="lvStart" disabled>Live ON</button><button id="lvStop" disabled>Live OFF</button><button id="lvCal1" disabled>Βαθμονόμηση CH1</button><button id="lvCal2" disabled>Βαθμονόμηση CH2</button><button id="lvCalReset" disabled>Προεπιλογές gain</button></div>
<p class="muted">Η βαθμονόμηση γίνεται με σταθερό σήμα, εκτός συμβάντος· περίμενε ~5 s και επιβεβαίωσε με το πολύμετρο. Το live αρχειοθετεί συμβάντα σε PQE09 με flag LIVE, σε βαθμονομημένα volts. DISC στον πίνακα συμβάντων = δείγματα που χάθηκαν στην είσοδο (ο χρόνος διατηρείται).</p><div id="lvMessage" role="status"></div></section>
<section><h2>Ρυθμίσεις καταγραφής</h2><div class="grid">
<label>Προϊστορία <output id="preV">30 s</output><input id="pre" type="range" min="5" max="120" step="5" value="30"></label>
<label>Μετά την επαναφορά <output id="postV">30 s</output><input id="post" type="range" min="5" max="120" step="5" value="30"></label>
<label>Διάρκεια δοκιμής <output id="durationV">5:00</output><input id="duration" type="range" min="1" max="600" step="1" value="300"></label></div>
<div class="grid"><div><small>PSRAM / προϊστορία</small><div class="metric" id="ram">1.20 MB</div></div><div><small>Εκτίμηση χωρίς συμπίεση</small><div class="metric" id="size">2.58 MB</div></div><div><small>Θεωρητικά αρχεία χωρίς συμπίεση</small><div class="metric" id="capacity">—</div></div></div>
<p class="muted">Η διάρκεια αφορά το συνθετικό σενάριο και την εκτίμηση, όχι όριο πραγματικής εισαγωγής. RMS ανά 10 ms. Η συμπίεση εξαρτάται από τα δεδομένα. Η εκτίμηση αφορά το ασυμπίεστο PQE09LE (96 B header, 32 B records), χωρίς επιπλέον event records, PQZ wrapper ή LittleFS overhead.</p><div class="controls"><button id="save">Αποθήκευση ρυθμίσεων</button><button id="defaults">Προεπιλογές</button><button id="demo">Δοκιμή και αρχειοθέτηση</button></div><div id="message" role="status"></div></section>
<section><h2>Αρχεία συμβάντων · File Manager</h2><p id="storageSummary" class="muted">Χώρος: —</p><p id="storageState" class="muted" role="status">Κατάσταση: —</p><p class="muted">Διατήρηση χωρίς αυτόματη διαγραφή. Προαιρετικό μέγιστο πλήθος .pqe: όταν επιτευχθεί, σταματά η αποθήκευση νέων αρχείων έως ότου ελευθερωθεί χώρος ή αυξηθεί το όριο. Τα .part δεν διαγράφονται ούτε προάγονται αυτόματα.</p><label>Μέγιστο πλήθος .pqe (0 = χωρίς όριο) <input id="quota" type="number" min="0" max="9999" step="1" value="0"></label><button id="quotaSave">Αποθήκευση ορίου</button><p class="muted">Η ελάχιστη κράτηση χώρου δεν εγγυάται ότι χωρά ολόκληρη η ομάδα. Η σειρά IDs δεν δηλώνει ηλικία.</p><button id="refresh">Ανανέωση λίστας</button> <input type="file" id="local" accept=".pqe,.part" aria-label="Άνοιγμα τοπικού PQE αρχείου"><div id="fileNotice" role="status" class="muted"></div><div id="files" class="scroll"></div></section>
<section><h2>Ανάλυση κυματομορφών</h2><div id="meta" class="muted">Επίλεξε αρχείο.</div><div class="legend"><span class="blue">● CH1</span><span class="orange">● CH2</span></div><div class="controls"><button id="all">Σύνολο</button><button id="trigger">Trigger ±50 ms</button><button id="zin">Zoom +</button><button id="zout">Zoom −</button><button id="left">◀</button><button id="right">▶</button><span id="range" class="muted"></span></div><canvas id="wave" aria-label="Κυματομορφή δύο καναλιών"></canvas><p class="muted">Πλήρη δείγματα πριν και για 1 s μετά το trigger. Τα υπόλοιπα δεν έχουν raw κυματομορφή.</p><canvas id="rms" aria-label="Ιστορικό RMS"></canvas><p class="muted">Κλικ σε εγγραφή για εστίαση. Ο χρόνος είναι σχετικός με το trigger. GAP: όρια στο πλέγμα δειγμάτων, με επιβεβαίωση διάρκειας. RMS: δεξιό άκρο παραθύρου 20 ms, ενημέρωση κάθε 10 ms· όχι ακριβής χρόνος φυσικής μεταβολής. OPEN: διάρκεια μέχρι την τελευταία ένδειξη, όχι επιβεβαιωμένη λήξη.</p><div class="scroll"><table><thead><tr><th>CH</th><th>Τύπος</th><th>Κατάσταση</th><th>Χρόνος έναρξης (s)</th><th>Χρόνος λήξης / τελευταίος (s)</th><th>Διάρκεια / ελάχιστη (ms)</th><th>Ακραίο RMS (V)</th><th>Βάση χρόνου</th></tr></thead><tbody id="events"></tbody></table></div></section></main>
<script>
'use strict';const $=id=>document.getElementById(id);let free=null, saved=null, busy=false, file=null, view=null;
const K=['NORMAL','GAP','SAG','SWELL','RMS_LOSS','DISC'];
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
function calc(){let v=values(),n=96+v.pre*40000+(10000+(v.post+v.duration)*100+1)*32; $('preV').textContent=v.pre+' s';$('postV').textContent=v.post+' s';$('durationV').textContent=Math.floor(v.duration/60)+':'+String(v.duration%60).padStart(2,'0');$('ram').textContent=(v.pre*.04).toFixed(2)+' MB';$('size').textContent=(n/1e6).toFixed(2)+' MB';$('capacity').textContent=free===null?'—':Math.floor(free/n);}
for(const k of ['pre','post','duration'])$(k).addEventListener('input',calc);
// Εμφανίζει μήνυμα κατάστασης.
function msg(s){$('message').textContent=s}
// Υποβάλλει αίτημα HTTP και ελέγχει την απάντηση.
// Το PIN παραμένει στη μνήμη της σελίδας, όχι στη διεύθυνση URL ή σε persistent storage.
const HTTP_TIMEOUT=8000, FILE_TIMEOUT=30000;
let tail=Promise.resolve(), pendingGets=new Map(), mutationPending=false, connected=false, refreshAfterReconnect=false;
function connection(ok,detail=''){
 if(ok&&!connected&&unlocked)refreshAfterReconnect=true;
 connected=ok;$('connection').dataset.offline=ok?'0':'1';$('connection').textContent=ok?'Συνδεδεμένο':'Εκτός σύνδεσης · αυτόματη επανασύνδεση'+(detail?' · '+detail:'');
 if(!ok){$('memState').textContent='Εκτός σύνδεσης · εμφανίζονται οι τελευταίες διαθέσιμες μετρήσεις.';for(const id of ['save','demo','quotaSave','clockBrowser','clockStop','csvCalSave','csvCalReset','previewStart','previewStop','lvStart','lvStop','lvCal1','lvCal2','lvCalReset'])$(id).disabled=true;clearSoftwarePreview('Εκτός σύνδεσης');for(const b of document.querySelectorAll('[data-delete]'))b.disabled=true;}
}
function request(url,opts={}){
 const method=opts.method||'GET',get=method==='GET';if(get&&pendingGets.has(url))return pendingGets.get(url).then(r=>r.clone());
 if(!get&&mutationPending)return Promise.reject(Error('Άλλη αλλαγή βρίσκεται σε εξέλιξη'));
 if(!get)mutationPending=true;
 const job=tail.then(async()=>{
  const controller=new AbortController(),timeout=url.startsWith('/api/file?')?FILE_TIMEOUT:HTTP_TIMEOUT;
  let timer;const deadline=new Promise((_,reject)=>{timer=setTimeout(()=>{controller.abort();reject(Error('HTTP timeout'))},timeout)});
  try{
   const r=await Promise.race([(async()=>{const r=await fetch(url,{...opts,signal:controller.signal,cache:'no-store',headers:{'X-VoltScope':'1','X-VoltScope-Pin':accessPin}});const body=await r.arrayBuffer();return new Response(body,{status:r.status,headers:r.headers})})(),deadline]);
   connection(true);if(!r.ok)throw Object.assign(Error(await r.text()),{http:true});return r;
  }catch(e){if(!e.http)connection(false,e.message);if(!get&&!e.http)throw Error(e.message+' · Η αλλαγή δεν επιβεβαιώθηκε. Έλεγξε την κατάσταση πριν επαναλάβεις.');throw e}
  finally{clearTimeout(timer)}
 });
 tail=job.catch(()=>{});if(get)pendingGets.set(url,job);
 // Each consumer receives an independent body stream.
 job.finally(()=>{if(get)pendingGets.delete(url);else mutationPending=false}).catch(()=>{});
 return job.then(r=>r.clone());
}
async function api(url,opts){return (await request(url,opts)).json()}
// Κάθε API ελέγχει το PIN στον ESP32, όχι μόνο στην οθόνη εισόδου.
async function unlock(pin){
 if(unlockPending||unlocked)return;
 unlockPending=true;accessPin=pin;
 try{
  await api('/api/clock');unlocked=true;
  $('pinPanel').hidden=true;$('app').hidden=false;
  await status(true);await list();await clockStatus();await diagnostics();await calibrationStatus();await lvStatus();
 }catch(e){if(!unlocked)accessPin='';$('pinMessage').textContent='Αποτυχία: '+e.message}
 finally{unlockPending=false}
}
$('pinForm').onsubmit=e=>{e.preventDefault();const p=$('pinInput').value;$('pinInput').value='';void unlock(p)};
// Ανανεώνει την κατάσταση σύνδεσης και αρχειοθέτησης.
let previewPending=false,previewSession=null,previewActive=false,previewHistory=[];
const PREVIEW_LIMIT=120;
function clearSoftwarePreview(message){previewHistory=[];previewSession=null;previewActive=false;$('previewState').textContent=message;for(const id of ['previewRms1','previewRms2'])$(id).textContent='—';drawSoftwarePreview()}
function showSoftwarePreview(p){
 if(!p||p.source!=='SYNTHETIC_ONLY'||!p.active){clearSoftwarePreview(p?'Ανενεργή · μόνο συνθετική πηγή':'Μη διαθέσιμη');$('previewStart').disabled=!connected||busy||previewPending||!p;$('previewStop').disabled=true;return;}
 previewActive=true;
 if(previewSession!==p.session){previewHistory=[];previewSession=p.session;}
 $('previewState').textContent='ΣΥΝΘΕΤΙΚΗ ΡΟΗ · δείγματα '+p.frames+' · εκκρεμή '+p.lagPairs;
 $('previewStart').disabled=true;$('previewStop').disabled=!connected||previewPending;
 const values=Array.isArray(p.rms)?p.rms:[null,null];
 for(let k=0;k<2;k++)$('previewRms'+(k+1)).textContent=Number.isFinite(values[k])?values[k].toFixed(2):'—';
 const now=performance.now()/1000;
 if(!previewHistory.length||previewHistory.at(-1).frames!==p.frames){previewHistory.push({t:now,frames:p.frames,values:[0,1].map(k=>Number.isFinite(values[k])?values[k]:null)});if(previewHistory.length>PREVIEW_LIMIT)previewHistory.shift();}
 drawSoftwarePreview();
}
function drawSoftwarePreview(){
 const c=$('previewTrend'),w=c.clientWidth,h=c.clientHeight;if(!w||!h)return;
 const dpr=Math.min(window.devicePixelRatio||1,2);c.width=Math.round(w*dpr);c.height=Math.round(h*dpr);const g=c.getContext('2d');g.scale(dpr,dpr);g.font='11px system-ui';g.fillStyle='#a9bcc8';g.fillText('Συνθετικό RMS · CH1 / CH2',8,15);
 if(!previewHistory.length||w<80||h<60)return;
 const l=44,r=w-12,top=26,b=h-26,base=previewHistory[0].t,span=Math.max(1,previewHistory.at(-1).t-base),max=Math.max(1,...previewHistory.flatMap(p=>p.values.filter(Number.isFinite)))*1.1;
 for(let k=0;k<=3;k++){const y=b-(b-top)*k/3;g.strokeStyle='#354956';g.beginPath();g.moveTo(l,y);g.lineTo(r,y);g.stroke();g.fillText((max*k/3).toFixed(0),3,y+3);}
 g.fillText('0 s',l,h-7);g.textAlign='right';g.fillText(span.toFixed(0)+' s',r,h-7);g.textAlign='left';
 for(let k=0;k<2;k++){g.strokeStyle=k?'#ffc06d':'#69b8ff';g.fillStyle=g.strokeStyle;g.beginPath();let prev=null,last=null;
  for(const p of previewHistory){if(!Number.isFinite(p.values[k])){prev=null;continue;}const x=l+(p.t-base)/span*(r-l),y=b-p.values[k]/max*(b-top);if(!prev||p.t-prev.t>10)g.moveTo(x,y);else g.lineTo(x,y);prev=p;last={x,y};}g.stroke();if(last)g.fillRect(last.x-2,last.y-2,4,4);
 }
}
async function previewAction(start){
 if(previewPending||!connected||(start?(busy||previewActive):!previewActive))return;
 previewPending=true;$('previewStart').disabled=$('previewStop').disabled=true;
 try{const p=await api(start?'/api/preview/start':'/api/preview/stop',{method:'POST'});busy=!!p.active;showSoftwarePreview(p);$('previewMessage').textContent=start?'Η συνθετική ροή ξεκίνησε.':'Η συνθετική ροή σταμάτησε.';}
 catch(e){$('previewMessage').textContent=e.message;}
 finally{previewPending=false;await status();}
}
$('previewStart').onclick=()=>void previewAction(true);$('previewStop').onclick=()=>void previewAction(false);
let statusPending=false;
async function status(initial=false){if(statusPending)return;statusPending=true;try{
 const wasBusy=busy;let s=await api('/api/status');busy=s.busy;free=s.free;showSoftwarePreview(s.preview);
 if(initial){saved=s.settings;set(saved);$('quota').value=String(s.quota)}
 $('status').textContent=(s.busy?'Επεξεργασία / εγγραφή':'Έτοιμο')+' · '+(s.mounted?'LittleFS '+(free===null?'—':(free/1048576).toFixed(2)+' MiB ελεύθερα'):'LittleFS μη διαθέσιμο')+' · saved '+s.committed+' · errors '+s.errors+' · missed '+s.missed+' · overflows '+s.overflows;
 $('storageSummary').textContent=free===null||s.total===null?'Χώρος: '+(s.busy?'ενεργή συνεδρία':'μη διαθέσιμος'):'LittleFS: '+((s.total-free)/1048576).toFixed(2)+' / '+(s.total/1048576).toFixed(2)+' MiB σε χρήση · '+(free/1048576).toFixed(2)+' MiB ελεύθερα';
 $('storageState').textContent='Κατάσταση: '+s.storageState+' · .pqe: '+(s.completedFiles<0?'—':s.completedFiles)+' / '+(s.quota||'χωρίς όριο')+' · ελάχιστη κράτηση '+(s.minimumBytes/1048576).toFixed(2)+' MiB · τελευταία αποθήκευση: '+s.storageLast;
 calibrationControls();$('quotaSave').disabled=busy||!s.mounted;$('save').disabled=busy;$('demo').disabled=busy||!s.mounted||s.storageState!=='OK';calc();
 for(const b of document.querySelectorAll('[data-delete]'))b.disabled=busy||fileMutationPending;
 if(!initial&&s.mounted&&!busy&&(wasBusy||lastCommitted!==null&&lastCommitted!==s.committed))void list();
 lastCommitted=s.committed;
 }catch(e){$('status').textContent='Σφάλμα σύνδεσης: '+e.message}finally{statusPending=false}}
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
    b.onclick=()=>loadArchive(f.name,async()=>{if(f.bytes>16*1024*1024)throw Error('Αρχείο >16 MiB');return (await request('/api/file?name='+encodeURIComponent(f.name))).arrayBuffer()});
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
$('refresh').onclick=list;$('local').onchange=e=>{const f=e.target.files[0];e.target.value='';if(f)void loadArchive(f.name,()=>{if(f.size>16*1024*1024)throw Error('Αρχείο >16 MiB');return f.arrayBuffer()})};
// Υπολογίζει CRC32 στον browser.
function crc32(bytes){let c=0xffffffff;for(let b of bytes){c^=b;for(let i=0;i<8;i++)c=(c>>>1)^((c&1)?0xedb88320:0)}return (c^0xffffffff)>>>0}
// Εμφανίζει τους διαγνωστικούς μετρητές.
async function diagnostics(){try{let d=await api('/api/diagnostics');let root=$('diagnostics'),table=document.createElement('table');
const names={frames:'Ζεύγη δειγμάτων (64 bit)',reset:'Αιτία τελευταίου reset',resetCode:'Κωδικός reset',uptimeSec:'Uptime (s)',heapFree:'Ελεύθερη εσωτερική RAM (B)',heapMin:'Ελάχιστη ελεύθερη RAM (B)',psramFree:'Ελεύθερη PSRAM (B)',psramMin:'Ελάχιστη ελεύθερη PSRAM (B)',psramLargest:'Μέγιστο διαθέσιμο block PSRAM (B)',heapLargest:'Μέγιστο διαθέσιμο block RAM (B)',replayCalReady:'NVS calibration ready',replayCalRevision:'Calibration revision',queuePending:'Εκκρεμή blocks',queueHighWater:'Μέγιστη πληρότητα ουράς',writerTimeouts:'Timeouts writer',rejectedRows:'Απορριφθείσες γραμμές CSV',historySkipped:'Ζεύγη εκτός ring κατά snapshot',rearms:'Επανοπλίσεις',previewDropped:'Εγγραφές εκτός serial preview',bootPartials:'.part στην εκκίνηση',partials:'.part τώρα',storageDenied:'Απορριφθείσες ενάρξεις storage',storageLast:'Τελευταία κατάσταση storage',lastMinimumBytes:'Τελευταία ελάχιστη κράτηση (B)',writerErrors:'Σφάλματα writer',missed:'Μη αποθηκευμένες ομάδες',overflows:'Υπερχειλίσεις ουράς'};
for(let [k,label] of Object.entries(names)){let tr=document.createElement('tr');for(let v of [label,d[k]===-1?'Μη διαθέσιμο':d[k]]){let td=document.createElement('td');td.textContent=v;tr.append(td)}table.append(tr)}root.replaceChildren(table);memorySample(d);
}catch(e){$('diagnostics').textContent=e.message}}
$('diagRefresh').onclick=diagnostics;
let calProfile=null,calDirty=false,calPending=false,editRevision=null;
const calIds=['g1','o1','g2','o2'];
for(const id of calIds)$(id).addEventListener('input',()=>{if(!calDirty)editRevision=calProfile?.revision;calDirty=true});
function calibrationControls(){for(const id of ['csvCalSave','csvCalReset'])$(id).disabled=!connected||busy||calPending||!calProfile?.ready||(calDirty&&editRevision!==calProfile.revision);}
function showCalibration(p,force=false){calProfile=p;$('calState').textContent=p.ready?'NVS OK · schema '+p.schema+' · revision '+p.revision:'NVS μη διαθέσιμη · CSV απενεργοποιημένο';if(force||!calDirty){for(let i=0;i<4;i++)$(calIds[i]).value=p.coeff[i];calDirty=false;editRevision=p.revision}else if(editRevision!==p.revision){$('calState').textContent+=' · Άλλαξε το προφίλ: κάνε ανάγνωση πριν αποθηκεύσεις.'}calibrationControls()}
async function calibrationStatus(force=false){if(calPending)return;try{showCalibration(await api('/api/replaycal'),force)}catch(e){$('calState').textContent=e.message;calProfile=null;calibrationControls()}}
async function saveCalibration(reset=false){if(calPending||!calProfile?.ready||busy)return;calPending=true;calibrationControls();try{
 const values=reset?[1,0,1,0]:calIds.map(id=>$(id).value.trim());if(values.some((v,i)=>v===''||!Number.isFinite(Number(v))||(i%2===0?(Number(v)<=0||Number(v)>100):Math.abs(Number(v))>3276.7)))throw Error('Μη έγκυρο gain / offset');
 const body=new URLSearchParams({revision:calDirty?(editRevision||''):calProfile.revision,g1:values[0],o1:values[1],g2:values[2],o2:values[3]});showCalibration(await api('/api/replaycal',{method:'POST',body}),true);$('csvCalMessage').textContent='Αποθηκεύτηκε στη NVS · revision '+calProfile.revision;
 }catch(e){$('csvCalMessage').textContent=e.message;calProfile=null}finally{calPending=false;calibrationControls();if(!calProfile)await calibrationStatus()}}
$('csvCalForm').onsubmit=e=>{e.preventDefault();void saveCalibration()};$('csvCalReset').onclick=()=>saveCalibration(true);$('csvCalReload').onclick=()=>calibrationStatus(true);
const memoryHistory=[],MEM_LIMIT=360;let lastMemUptime=null;
function memorySample(d){const u=Number(d.uptimeSec),now=performance.now()/1000;if(!Number.isFinite(u))return;if(lastMemUptime!==null&&u<lastMemUptime)memoryHistory.length=0;lastMemUptime=u;const keys=['heapFree','heapLargest','psramFree','psramLargest'];if(!keys.every(k=>typeof d[k]==='number'&&Number.isFinite(d[k])&&d[k]>=0))return;const p={t:now,values:keys.map(k=>d[k]/1024)};if(memoryHistory.length&&now-memoryHistory.at(-1).t<1)memoryHistory[memoryHistory.length-1]=p;else memoryHistory.push(p);if(memoryHistory.length>MEM_LIMIT)memoryHistory.shift();drawMemory()}
function drawMemory(){for(const [id,offset,title] of [['heapTrend',0,'Heap · KiB'],['psramTrend',2,'PSRAM · KiB']]){const c=$(id),w=c.clientWidth,h=c.clientHeight;if(!w||!h)continue;const dpr=Math.min(window.devicePixelRatio||1,2);c.width=w*dpr;c.height=h*dpr;const g=c.getContext('2d');g.scale(dpr,dpr);g.font='11px system-ui';g.fillStyle='#a9bcc8';g.fillText(title,8,15);if(!memoryHistory.length)continue;const l=52,r=w-12,top=26,b=h-26,base=memoryHistory[0].t,span=Math.max(1,memoryHistory.at(-1).t-base),max=Math.max(1,...memoryHistory.flatMap(p=>p.values.slice(offset,offset+2)));for(let i=0;i<=3;i++){const y=b-(b-top)*i/3;g.strokeStyle='#354956';g.beginPath();g.moveTo(l,y);g.lineTo(r,y);g.stroke();g.fillText((max*i/3).toFixed(0),3,y+3)}g.fillText('0 s',l,h-7);g.textAlign='right';g.fillText(span.toFixed(0)+' s',r,h-7);g.textAlign='left';for(let j=0;j<2;j++){g.strokeStyle=j?'#ffc06d':'#69b8ff';g.fillStyle=g.strokeStyle;g.beginPath();memoryHistory.forEach((p,i)=>{const x=l+(p.t-base)/span*(r-l),y=b-p.values[offset+j]/max*(b-top);if(!i||p.t-memoryHistory[i-1].t>25)g.moveTo(x,y);else g.lineTo(x,y)});g.stroke();const p=memoryHistory.at(-1);g.fillRect(l+(p.t-base)/span*(r-l)-2,b-p.values[offset+j]/max*(b-top)-2,4,4)}}$('memState').textContent='Ιστορικό μνήμης: '+memoryHistory.length+' / '+MEM_LIMIT+' · '+(connected?'τελευταίες μετρήσεις':'εκτός σύνδεσης, τελευταίες διαθέσιμες μετρήσεις')}

// Αποσυμπιέζει και ελέγχει το περίβλημα PQZ09LE.
function unwrapPQZ(buf){
 let d=new DataView(buf),bytes=new Uint8Array(buf);if(bytes.length<8||String.fromCharCode(...bytes.slice(0,8))!=='PQZ09LE\0')return {buf,wrapper:'UNPACKED'};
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
function parsePQE(buf,allowPartial=false){
 const stored=buf.byteLength;if(stored>16*1024*1024)throw Error('File exceeds 16 MiB');
 const unwrapped=unwrapPQZ(buf);buf=unwrapped.buf;const wrapper=unwrapped.wrapper,d=new DataView(buf);
 if(d.byteLength<96)throw Error('Incomplete or unsupported PQE09 header');
 if(String.fromCharCode(...new Uint8Array(buf,0,8))!=='PQE09LE\0')throw Error('Only PQE09LE supported');
 const fs=d.getUint32(8,true),flags=d.getUint32(12,true),first=d.getBigUint64(16,true),count64=d.getBigUint64(24,true),trigger=d.getBigUint64(32,true),origin=d.getBigUint64(40,true),revision=d.getBigUint64(48,true),schema=d.getUint32(92,true);
 const coeff=[d.getFloat64(56,true),d.getFloat64(64,true),d.getFloat64(72,true),d.getFloat64(80,true)],replay=!!(flags&1);
 const nonIdentity=coeff[0]!==1||coeff[1]!==0||coeff[2]!==1||coeff[3]!==0;
 if(fs!==10000||!(flags&8)||count64>1200000n||first+count64!==trigger||schema!==1||replay!==(revision>0n)||(!replay&&nonIdentity)||!!(flags&64)!==(replay&&nonIdentity)||coeff.some((v,i)=>!Number.isFinite(v)||(i%2===0?(v<=0||v>100):Math.abs(v)>3276.7)))throw Error('Invalid PQE09 header or calibration');
 const count=Number(count64),n=Math.min(count,Math.floor((d.byteLength-96)/4));let integrity='CRC_UNVERIFIED_PARTIAL',status='PARTIAL_NO_FOOTER';
 const raw={t:new Float64Array(n+10000),a:new Float32Array(n+10000),b:new Float32Array(n+10000),n:0},rms={t:[],a:[],b:[]},events=[];let at=96;
 // Subtract in integer space before converting to plotting coordinates.
 const t=i=>{const delta=i-trigger;if(delta>9007199254740991n||delta< -9007199254740991n)throw Error('Relative plotting range exceeded');return Number(delta)/fs;};
 function rawPush(i,a,b){if(raw.n>=raw.t.length)throw Error('Too many raw records');let j=raw.n++;raw.t[j]=t(i);raw.a[j]=a===-32768?NaN:a/10;raw.b[j]=b===-32768?NaN:b/10}
 for(let i=0;i<n;i++,at+=4)rawPush(first+BigInt(i),d.getInt16(at,true),d.getInt16(at+2,true));let end=t(first+BigInt(n));
 if(n===count)for(;at+32<=d.byteLength;at+=32){
  const type=d.getUint8(at),ch=d.getUint8(at+1),kind=d.getUint8(at+2),rf=d.getUint8(at+3),idx=d.getBigUint64(at+8,true),arg=d.getBigUint64(at+16,true),val=d.getBigUint64(at+24,true);
  if(d.getUint32(at+4,true)!==0)throw Error('Invalid record reserved field');end=Math.max(end,t(idx));
  if(type===1||type===2){if(arg>0xffffffffn||val!==0n)throw Error('Invalid sample payload');const a=Number(arg);if(type===1){rms.t.push(t(idx));rms.a.push((a&65535)/10);rms.b.push((a>>>16)/10)}else rawPush(idx,(a<<16)>>16,a>>16)}
  else if(type===3){if(arg<idx||val>0xffffffffn)throw Error('Invalid event record');events.push({ch,kind,open:!!(rf&1),start:t(idx),end:t(arg),startIndex:idx.toString(),endIndex:arg.toString(),extreme:(kind===1||kind===5)?null:Number(val)/10});end=Math.max(end,t(arg))}
  else if(type===4){status=({1:'COMPLETE',2:'INPUT_END',3:'ABORTED'})[rf];if(!status||at+32!==d.byteLength||val>0xffffffffn||crc32(new Uint8Array(buf,0,at+24))!==Number(val))throw Error('Invalid footer or CRC32 mismatch');integrity='CRC_OK';break}
  else throw Error('Unknown record type '+type);
 }
 if(wrapper==='PACKED_COMPLETE'&&integrity!=='CRC_OK')throw Error('Complete wrapper lacks verified PQE09 footer');
 if(wrapper==='PACKED_PARTIAL'){if(!allowPartial)throw Error('PACKED_PARTIAL: missing or truncated PQZ09 terminator');status='PARTIAL_WRAPPER';}
 if(!allowPartial&&integrity!=='CRC_OK')throw Error('Incomplete PQE09 footer');
 return {raw,rms,events,status,min:t(first),max:Math.max(end,t(first)+.001),count,n,integrity,wrapper,stored,expanded:buf.byteLength,hysteresis:!!(flags&16),replayCal:!!(flags&64),replay,revision:revision.toString(),schema,coeff,first:first.toString(),trigger:trigger.toString(),origin:origin.toString(),clock:archiveClockInfo(d.getUint32(88,true),flags)};
}
// Ανοίγει αρχείο και ενημερώνει γραφήματα και συμβάντα.
function clearFile(message){file=null;view=null;$('meta').textContent=message;$('range').textContent='';$('events').replaceChildren();for(const id of ['wave','rms']){let c=$(id);c.getContext('2d').clearRect(0,0,c.width,c.height)}for(const id of ['all','trigger','zin','zout','left','right'])$(id).disabled=true;}
let selectionEpoch=0;
async function loadArchive(name,read){const epoch=++selectionEpoch;clearFile('Ανάγνωση '+name);try{const buf=await read();if(epoch!==selectionEpoch)return;openFile(buf,name);msg('')}catch(e){if(epoch!==selectionEpoch)return;clearFile(name+' · INVALID: '+e.message);msg(e.message)}}
function openFile(buf,name){let p;try{p=parsePQE(buf,name.endsWith('.part'))}catch(e){clearFile(name+' · INVALID: '+e.message);throw e}for(const id of ['all','trigger','zin','zout','left','right'])$(id).disabled=false;file=p;let maxRaw=400,maxRms=300;for(let i=0;i<p.raw.n;i++){let a=p.raw.a[i],b=p.raw.b[i];if(Number.isFinite(a))maxRaw=Math.max(maxRaw,Math.abs(a));if(Number.isFinite(b))maxRaw=Math.max(maxRaw,Math.abs(b))}for(let i=0;i<p.rms.t.length;i++)maxRms=Math.max(maxRms,p.rms.a[i],p.rms.b[i]);p.maxRaw=maxRaw;p.maxRms=maxRms;view=[p.min,p.max];$('meta').textContent=name+' · '+p.status+' · '+p.integrity+' · '+p.wrapper+' · '+(p.stored/1e6).toFixed(3)+' MB / '+(p.expanded/1e6).toFixed(3)+' MB expanded'+(name.endsWith('.part')?' · NOT FINALIZED':'')+' · '+p.n+'/'+p.count+' pre pairs · '+p.events.length+' event records · '+(p.hysteresis?'RMS profile V1.3 hysteresis':'RMS profile not marked')+(' · first='+p.first+' trigger='+p.trigger+' origin_us='+p.origin+' · '+(p.replay?'CSV calibration schema '+p.schema+' rev '+p.revision:'Synthetic / identity')+' · CH1 G='+p.coeff[0]+' O='+p.coeff[1]+' · CH2 G='+p.coeff[2]+' O='+p.coeff[3])+' · '+(p.clock.seconds?'Processing: '+greekTime(p.clock.seconds)+' ('+p.clock.source+', '+isoTime(p.clock.seconds)+')':'Processing time: unknown');let body=$('events');body.replaceChildren();for(let e of p.events){let tr=document.createElement('tr');for(let s of [e.ch,K[e.kind]||'UNKNOWN',e.open?'OPEN':'CLOSED',e.start.toFixed(4),e.end.toFixed(4),(e.open?'≥ ':'')+((e.end-e.start)*1000).toFixed(1),e.extreme===null?'—':e.extreme.toFixed(1),(e.kind===1||e.kind===5)?'Sample grid':'RMS window end']){let td=document.createElement('td');td.textContent=s;tr.append(td)}tr.onclick=()=>{let span=Math.max(.1,e.end-e.start);setView(e.start-span*.15,e.end+span*.15)};body.append(tr)}draw()}
// Εφαρμόζει νέο ορατό χρονικό διάστημα.
function setView(a,b){if(!file)return;let span=Math.max(.001,Math.min(file.max-file.min,b-a));a=Math.max(file.min,Math.min(a,file.max-span));view=[a,a+span];draw()}
// Βρίσκει τον πρώτο δείκτη με χρόνο μεγαλύτερο ή ίσο από το ζητούμενο.
function lower(t,n,v){let a=0,b=n;while(a<b){let m=(a+b)>>>1;if(t[m]<v)a=m+1;else b=m}return a}
// Σχεδιάζει τα δύο κανάλια στον κοινό άξονα χρόνου.
function plot(id,series,n,title,limit,step){let c=$(id),dpr=window.devicePixelRatio||1,w=Math.max(1,c.clientWidth),h=c.clientHeight;c.width=w*dpr;c.height=h*dpr;let g=c.getContext('2d');g.scale(dpr,dpr);let l=w<380?44:56,r=w-12,top=28,bottom=h-36,pw=r-l,ph=bottom-top;g.font=(w<380?10:12)+'px system-ui';g.fillStyle='#a9bcc8';g.fillText(title,12,17);if(!view)return;let [a,b]=view;const x=t=>l+(t-a)/(b-a)*pw,y=v=>bottom-(v-limit[0])/(limit[1]-limit[0])*ph;g.strokeStyle='#354956';for(let j=0;j<=4;j++){let v=limit[0]+(limit[1]-limit[0])*j/4;g.beginPath();g.moveTo(l,y(v));g.lineTo(r,y(v));g.stroke();g.fillText(v.toFixed(0),5,y(v)+4);}const ticks=Math.max(2,Math.min(6,Math.floor(pw/85))),digits=Math.min(6,Math.max(1,Math.ceil(-Math.log10((b-a)/ticks))+1));let lastRight=-Infinity;for(let j=0;j<=ticks;j++){const t=a+(b-a)*j/ticks,label=t.toFixed(digits),tw=g.measureText(label).width,px=Math.max(l,Math.min(r-tw,x(t)-tw/2));if(px>=lastRight+5){g.fillText(label,px,h-17);lastRight=px+tw}}g.textAlign='right';g.fillText('s',r,h-4);g.textAlign='left';g.save();g.beginPath();g.rect(l,top,pw,ph);g.clip();if(a<=0&&b>=0){g.strokeStyle='#e98786';g.setLineDash([4,3]);g.beginPath();g.moveTo(x(0),top);g.lineTo(x(0),bottom);g.stroke();g.setLineDash([])}
let start=lower(series.t,n,a),end=lower(series.t,n,b+1e-10);for(let k of ['a','b']){g.strokeStyle=k==='a'?'#69b8ff':'#ffc06d';g.lineWidth=1.2;g.beginPath();if(end-start<=pw*3){for(let i=start;i<end;i++){if(!Number.isFinite(series[k][i]))continue;let px=x(series.t[i]),py=y(series[k][i]);if(i===start||!Number.isFinite(series[k][i-1])||series.t[i]-series.t[i-1]>step*1.5)g.moveTo(px,py);else g.lineTo(px,py)}}else{let i=start;while(i<end){let bin=Math.floor(x(series.t[i])),lo=Infinity,hi=-Infinity;do{let v=series[k][i++];if(Number.isFinite(v)){lo=Math.min(lo,v);hi=Math.max(hi,v)}}while(i<end&&Math.floor(x(series.t[i]))===bin);if(lo!==Infinity){g.moveTo(bin,y(lo));g.lineTo(bin,y(hi))}}}g.stroke()}g.restore();}
// Ανανεώνει τα γραφήματα raw και RMS.
function draw(){if(!file||!view)return;let [a,b]=view;$('range').textContent=a.toFixed(3)+' … '+b.toFixed(3)+' s';let {maxRaw,maxRms}=file;plot('wave',file.raw,file.raw.n,'Raw · V',[-maxRaw,maxRaw],.0001);plot('rms',file.rms,file.rms.t.length,'RMS · V',[0,maxRms],.01)}
$('all').onclick=()=>file&&setView(file.min,file.max);$('trigger').onclick=()=>setView(-.05,.05);$('zin').onclick=()=>{if(view){let [a,b]=view;setView(a+(b-a)/4,b-(b-a)/4)}};$('zout').onclick=()=>{if(view){let [a,b]=view;setView(a-(b-a)/2,b+(b-a)/2)}};for(let [id,m] of [['left',-.5],['right',.5]])$(id).onclick=()=>{if(view){let [a,b]=view,s=(b-a)*m;setView(a+s,b+s)}};
async function lvStatus(){try{
 const s=await api('/api/live');
 $('lvState').textContent=(s.running?'LIVE ON':'LIVE OFF')+' · '+s.rateHz.toFixed(1)+' ζεύγη/s'+(s.running&&!s.rateOk?' ⚠ αναμενόμενο 10000':'')+' · ovf '+s.ovf+' · lost '+s.lostPairs+' · disc '+s.disc+' · slips '+s.slips+' · max gap '+s.maxGapMs.toFixed(1)+' ms · restarts '+s.restarts+(s.running&&!s.biasOk?' · ⚠ πόλωση εκτός 1.2–2.1 V':'')+(s.adcCal?'':' · ADC χωρίς εργοστασιακή βαθμονόμηση');
 const body=$('lvRows');body.replaceChildren();
 s.ch.forEach((c,i)=>{const tr=document.createElement('tr');for(const v of [i+1,c.rms.toFixed(1),c.rmsAvg.toFixed(1),c.bias.toFixed(0),c.gain.toFixed(4),(c.mvMax-c.mvMin).toFixed(0),c.clip]){const td=document.createElement('td');td.textContent=v;tr.append(td)}body.append(tr)});
 $('lvStart').disabled=!connected||s.running||busy||previewActive;$('lvStop').disabled=!connected||!s.running;
 for(const id of ['lvCal1','lvCal2','lvCalReset'])$(id).disabled=!connected||!s.running||busy;
}catch(e){$('lvState').textContent='Live unavailable: '+e.message}}
async function lvAction(path,body,label){try{await api(path,{method:'POST',body:new URLSearchParams(body||{})});$('lvMessage').textContent=label+': OK'}catch(e){$('lvMessage').textContent=label+': '+e.message}await lvStatus();await status()}
$('lvStart').onclick=()=>void lvAction('/api/live/start',{},'Live ON');
$('lvStop').onclick=()=>void lvAction('/api/live/stop',{},'Live OFF');
$('lvCal1').onclick=()=>void lvAction('/api/cal/gain',{ch:'1',ref:$('lvRef1').value},'Gain CH1');
$('lvCal2').onclick=()=>void lvAction('/api/cal/gain',{ch:'2',ref:$('lvRef2').value},'Gain CH2');
$('lvCalReset').onclick=()=>void lvAction('/api/cal/reset',{},'Gain reset');
let pollPending=false,nextDiag=0,nextClock=0,nextCal=0;
async function poll(){if(!unlocked||unlockPending||pollPending)return;pollPending=true;try{await status();if(!connected)return;await lvStatus();const now=performance.now();if(refreshAfterReconnect){refreshAfterReconnect=false;await list();await calibrationStatus();nextClock=nextDiag=nextCal=0}if(now>=nextClock){nextClock=now+10000;await clockStatus()}if(now>=nextDiag){nextDiag=now+10000;await diagnostics()}if(now>=nextCal){nextCal=now+10000;await calibrationStatus()}}finally{pollPending=false}}
clearFile('Επίλεξε αρχείο.');window.addEventListener('resize',()=>{draw();drawMemory();drawSoftwarePreview()});setInterval(poll,2500);window.addEventListener('online',()=>void poll());
</script></html>)VOLTWEB";

// ============================================================================
// 15 | APPLICATION STATE, SERIAL & HTTP CONTROL
// ============================================================================
// Original module: VoltScope_S3_V10.ino
// Ρητές δηλώσεις συναρτήσεων πριν από τον κώδικα εφαρμογής.
static pq::ClockStamp archiveClock();
static const char* resetLabel();
static bool webBusy();
static bool persistReplayCal(const pq::CalProfile& next);
static bool loadReplayCal();
static void memoryCheck(bool baseline);
static bool storageBusy();
static bool startSoftwarePreview();
static void stopSoftwarePreview();
static void serviceSoftwarePreview();
static String softwarePreviewJson();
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
static void printEvent(unsigned ch,uint8_t kind,uint64_t start,uint64_t end,float extreme,bool open);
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
static String u64Json(uint64_t value);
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
static pq::SoftwarePreview softwarePreview;
static pq::FlashSink disk;
static pq::PackedSink packedDisk(disk);
static pq::AsyncWriter writer(packedDisk);
static pq::MultiArchive archive(writer);
static TaskHandle_t writerTask=nullptr;
static pq::Settings settings;
static Preferences prefs;
static bool prefsReady=false,webReady=false,running=false,demoPending=false;
static bool replayCalReady=false;
static constexpr const char* REPLAY_CAL_KEY="replaycal09";
static bool persistReplayCal(const pq::CalProfile& next){
 if(!prefsReady||!next.valid())return false;
 const auto blob=pq::CalBlob::encode(next);
 if(prefs.putBytes(REPLAY_CAL_KEY,&blob,sizeof blob)!=sizeof blob){replayCalReady=false;return false;}
 pq::CalBlob verify{};
 if(prefs.getBytesLength(REPLAY_CAL_KEY)!=sizeof verify||prefs.getBytes(REPLAY_CAL_KEY,&verify,sizeof verify)!=sizeof verify||!verify.valid()||memcmp(&blob,&verify,sizeof blob)!=0){replayCalReady=false;return false;}
 input.profile=verify.profile;replayCalReady=true;return true;
}
static bool loadReplayCal(){
 if(!prefsReady)return false;
 if(!prefs.isKey(REPLAY_CAL_KEY))return persistReplayCal(pq::CalProfile{});
 pq::CalBlob blob{};
 if(prefs.getBytesLength(REPLAY_CAL_KEY)!=sizeof blob||prefs.getBytes(REPLAY_CAL_KEY,&blob,sizeof blob)!=sizeof blob||!blob.valid())return false;
 input.profile=blob.profile;return true;
}
static WebServer web(80);
static pq::ClockService clockService;
// Παρέχει στον archiver τη χρονοσήμανση επεξεργασίας.
static pq::ClockStamp archiveClock(){return clockService.stamp();}
static pq::Frame* historyMemory=nullptr;
static uint64_t rejectedRows=0,writerTimeouts=0;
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
// 15.1c | LIVE ADC · 2 × ZMPT101B → ADC1 continuous (DMA)
// ============================================================================
// Συνδεσμολογία (ESP32-S3): OUT1 → GPIO1 (ADC1_CH0), OUT2 → GPIO2 (ADC1_CH1).
// Κάθε OUT περνά από 1 kΩ και έχει 100 nF προς GND δίπλα στον ακροδέκτη.
// Όσο το live τρέχει, ο acquisition task είναι ο ΜΟΝΟΣ ιδιοκτήτης των engine,
// archive και longHistory. Το web και το Serial διαβάζουν μόνο snapshots
// (seqlock) και ατομικούς μετρητές, και αλλάζουν μόνο ατομικά gains.
// Χρειάζεται Arduino-ESP32 core 3.x (ESP-IDF 5.x). Οι δείκτες της μηχανής είναι 64-bit (RC7): δεν χρειάζεται rebase.
// Τα αρχεία PQE09 γράφονται σε βαθμονομημένα volts (το gain εφαρμόζεται πριν τη μηχανή), άρα η κεφαλίδα μένει με ταυτοτική βαθμονόμηση.

namespace live {
constexpr adc_channel_t CH_A=ADC_CHANNEL_0, CH_B=ADC_CHANNEL_1; // GPIO1, GPIO2
constexpr adc_atten_t ATTEN=adc_atten_t(3);   // 12 dB (ADC_ATTEN_DB_12, παλαιότερα ADC_ATTEN_DB_11)
constexpr uint32_t PAIRS_PER_FRAME=200;       // 20 ms ανά DMA frame
constexpr uint32_t FRAME_BYTES=PAIRS_PER_FRAME*2*sizeof(adc_digi_output_data_t);
constexpr uint32_t POOL_BYTES=32768;          // ~20 frames = ~400 ms απορρόφηση καθυστέρησης
constexpr uint32_t ADC_HZ=2*pq::FS;           // συνολικές μετατροπές/s για 2 κανάλια. Επαληθεύεται από το rateHz.
constexpr uint32_t BIAS_PAIRS=pq::FS;         // 1 s για αρχική εκτίμηση πόλωσης
constexpr uint32_t MAX_FILL=60*pq::FS;        // μεγαλύτερη απώλεια από 60 s → επανεκκίνηση της μηχανής
constexpr uint32_t PUBLISH_PAIRS=pq::FS/10;   // snapshot κάθε 100 ms
constexpr float BIAS_TAU_S=30.0f, AVG_TAU_S=2.0f, DEFAULT_GAIN=0.5f, DEFAULT_BIAS_MV=1650.0f;
constexpr uint16_t CLIP_LOW=8, CLIP_HIGH=4087;

struct Stats{
  float rms[2],rmsAvg[2],bias[2],gain[2],mvMin[2],mvMax[2];
  uint32_t clip[2]; uint8_t state[2],gap[2];
  uint64_t frames,dropped;   // αντίγραφα των 64-bit πεδίων της μηχανής (ασφαλή για ανάγνωση από άλλο task)
  float rateHz; bool rateOk,biasOk;
};
struct Cal{std::atomic<float> gain{DEFAULT_GAIN};};
struct Pipe{
  alignas(4) uint8_t acc[FRAME_BYTES]; size_t accLen=0; uint32_t expectSeq=0;
  bool havePending=false; uint16_t pendRaw=0;
  bool capturing=true; uint32_t capN=0,capSum[2]={0,0};
  float bias[2]={DEFAULT_BIAS_MV,DEFAULT_BIAS_MV}, biasAlpha=1.0f/(BIAS_TAU_S*pq::FS);
  float rmsAvg[2]={0,0}, mvMin[2]={65535.f,65535.f}, mvMax[2]={0,0};
  uint32_t clip[2]={0,0}, sincePub=0, rateN=0; int64_t rateT0=0;
  float rateHz=0; bool rateOk=true,biasOk=true;
};

static std::atomic<bool> on{false},stopReq{false};
static std::atomic<uint32_t> cOvf{0},cLostPairs{0},cDisc{0},cSlips{0},cSeqMissing{0},cFifoOver{0},cReadErr{0},cReads{0},cRestart{0},cMaxGapUs{0},gainStamp{0};
static Cal cal[2];
static Pipe P;
static uint64_t origin=0;                 // esp_timer µs στο δείγμα 0 της τρέχουσας εποχής
static TaskHandle_t task=nullptr;
static adc_continuous_handle_t adc=nullptr;
static uint16_t mvLut[4096];static bool lutReady=false,adcCalibrated=false;
static std::atomic<uint32_t> seqIsr{0},fifoW{0},fifoR{0};static uint32_t seqFifo[128];
static std::atomic<uint32_t> statSeq{0};static Stats stats;
static uint8_t rdBuf[2048];

// ISR: κάθε DMA frame που αποθηκεύτηκε στο pool καταχωρίζει τον αύξοντα αριθμό του.
static bool IRAM_ATTR onFrameDone(adc_continuous_handle_t,const adc_continuous_evt_data_t*,void*){
  const uint32_t s=seqIsr.fetch_add(1,std::memory_order_relaxed);
  const uint32_t w=fifoW.load(std::memory_order_relaxed);
  if(w-fifoR.load(std::memory_order_acquire)<128){seqFifo[w&127]=s;fifoW.store(w+1,std::memory_order_release);}
  else cFifoOver.fetch_add(1,std::memory_order_relaxed);
  return false;
}
// ISR: το pool γέμισε και ο driver πέταξε ένα ολόκληρο frame. Ο αύξων αριθμός προχωρά χωρίς καταχώριση.
static bool IRAM_ATTR onPoolOverflow(adc_continuous_handle_t,const adc_continuous_evt_data_t*,void*){
  seqIsr.fetch_add(1,std::memory_order_relaxed);cOvf.fetch_add(1,std::memory_order_relaxed);return false;
}
// Παίρνει τον αριθμό του επόμενου παραδοθέντος frame. Το callback τρέχει αμέσως μετά την αποθήκευση, οπότε επιτρέπεται μικρή αναμονή.
static bool popSeq(uint32_t& s){
  for(int tries=0;tries<20;++tries){
    const uint32_t r=fifoR.load(std::memory_order_relaxed);
    if(r!=fifoW.load(std::memory_order_acquire)){s=seqFifo[r&127];fifoR.store(r+1,std::memory_order_release);return true;}
    delayMicroseconds(20);
  }
  return false;
}
// Πίνακας raw → mV από τη βαθμονόμηση του κατασκευαστή. Χωρίς αυτήν, χρησιμοποιείται ονομαστική γραμμική προσέγγιση.
static void buildLut(){
  adc_cali_handle_t h=nullptr;
  adc_cali_curve_fitting_config_t cfg={};cfg.unit_id=ADC_UNIT_1;cfg.atten=ATTEN;cfg.bitwidth=ADC_BITWIDTH_12;
  adcCalibrated=adc_cali_create_scheme_curve_fitting(&cfg,&h)==ESP_OK;
  for(uint32_t r=0;r<4096;++r){
    int mv=0;
    if(adcCalibrated&&adc_cali_raw_to_voltage(h,int(r),&mv)==ESP_OK&&mv>=0)mvLut[r]=uint16_t(mv);
    else mvLut[r]=uint16_t((r*3100u+2047u)/4095u);
  }
  if(h)adc_cali_delete_scheme_curve_fitting(h);
  lutReady=true;
}
// Δημιουργεί και ρυθμίζει τον ADC1 σε συνεχή λειτουργία με DMA.
static esp_err_t adcInit(){
  adc_continuous_handle_cfg_t hc={};hc.max_store_buf_size=POOL_BYTES;hc.conv_frame_size=FRAME_BYTES;
  esp_err_t e=adc_continuous_new_handle(&hc,&adc);if(e!=ESP_OK){adc=nullptr;return e;}
  adc_digi_pattern_config_t pat[2]={};const adc_channel_t chs[2]={CH_A,CH_B};
  for(int i=0;i<2;++i){pat[i].atten=ATTEN;pat[i].channel=chs[i];pat[i].unit=ADC_UNIT_1;pat[i].bit_width=ADC_BITWIDTH_12;}
  adc_continuous_config_t cc={};cc.pattern_num=2;cc.adc_pattern=pat;cc.sample_freq_hz=ADC_HZ;
  cc.conv_mode=ADC_CONV_SINGLE_UNIT_1;cc.format=ADC_DIGI_OUTPUT_FORMAT_TYPE2;
  e=adc_continuous_config(adc,&cc);
  if(e==ESP_OK){adc_continuous_evt_cbs_t cbs={};cbs.on_conv_done=onFrameDone;cbs.on_pool_ovf=onPoolOverflow;e=adc_continuous_register_event_callbacks(adc,&cbs,nullptr);}
  if(e!=ESP_OK){adc_continuous_deinit(adc);adc=nullptr;}
  return e;
}
// Μετατροπή mV → δέκατα του volt δικτύου, με περιορισμό ώστε να μην παραχθεί ποτέ η τιμή-φρουρός.
static inline int16_t deci(float mv,float bias,float gain){
  float v=(mv-bias)*gain*10.0f;
  if(v>32000.0f)v=32000.0f;else if(v<-32000.0f)v=-32000.0f;
  return int16_t(lrintf(v));
}
static void startCapture(Pipe& p){p.capturing=true;p.capN=0;p.capSum[0]=p.capSum[1]=0;p.havePending=false;}
// Snapshot για web/Serial. Ο writer αυξάνει τον μετρητή πριν και μετά. Ο αναγνώστης επαναλαμβάνει αν δει περιττό ή αλλαγμένο μετρητή.
static void publishStats(const Stats& s){
  const uint32_t a=statSeq.load(std::memory_order_relaxed);
  statSeq.store(a+1,std::memory_order_relaxed);std::atomic_thread_fence(std::memory_order_release);
  stats=s;statSeq.store(a+2,std::memory_order_release);
}
static Stats readStats(){
  Stats s;
  for(int i=0;i<200;++i){
    const uint32_t a=statSeq.load(std::memory_order_acquire);if(a&1)continue;
    s=stats;std::atomic_thread_fence(std::memory_order_acquire);
    if(statSeq.load(std::memory_order_relaxed)==a)return s;
  }
  return s;
}
// Συγκεντρώνει στατιστικά 100 ms και μετρά τον πραγματικό ρυθμό δειγματοληψίας.
static void publish(Pipe& p){
  Stats s={};
  for(int j=0;j<2;++j){
    const pq::Channel& c=engine.c[j];
    if(p.rmsAvg[j]==0.0f)p.rmsAvg[j]=c.rms;else p.rmsAvg[j]+=(c.rms-p.rmsAvg[j])*(0.1f/AVG_TAU_S);
    s.rms[j]=c.rms;s.rmsAvg[j]=p.rmsAvg[j];s.bias[j]=p.bias[j];s.gain[j]=cal[j].gain.load(std::memory_order_relaxed);
    s.mvMin[j]=p.mvMin[j]>p.mvMax[j]?0.0f:p.mvMin[j];s.mvMax[j]=p.mvMax[j];s.clip[j]=p.clip[j];
    s.state[j]=c.state;s.gap[j]=c.gapQualified?1:0;
    p.mvMin[j]=65535.f;p.mvMax[j]=0.f;
  }
  const int64_t now=esp_timer_get_time();
  if(p.rateT0==0){p.rateT0=now;p.rateN=0;}
  else if(now-p.rateT0>=1000000){
    p.rateHz=p.rateN*1.0e6f/float(now-p.rateT0);p.rateN=0;p.rateT0=now;
    p.rateOk=fabsf(p.rateHz-float(pq::FS))<=0.02f*float(pq::FS);
  }
  s.rateHz=p.rateHz;s.rateOk=p.rateOk;s.biasOk=p.biasOk;s.frames=engine.n;s.dropped=engine.dropped;
  publishStats(s);
}
// Πολύ μεγάλη απώλεια εισόδου: κλείνει η ενεργή ομάδα ως ABORTED και η μηχανή ξαναρχίζει (με νέα εκτίμηση πόλωσης).
static void hardRestart(Pipe& p){
  if(archive.active)archive.finish(engine,pq::ABORTED);
  engine.reset();archive.attempted=false;archive.quiet=false;
  startCapture(p);cRestart.fetch_add(1);
}
// Ένα ζεύγος δειγμάτων: βαθμονόμηση, παρακολούθηση πόλωσης και τροφοδοσία της μηχανής.
static void onPair(Pipe& p,uint16_t rawA,uint16_t rawB){
  ++p.rateN;
  const float mA=mvLut[rawA&4095],mB=mvLut[rawB&4095];
  if(rawA<=CLIP_LOW||rawA>=CLIP_HIGH)++p.clip[0];
  if(rawB<=CLIP_LOW||rawB>=CLIP_HIGH)++p.clip[1];
  if(mA<p.mvMin[0])p.mvMin[0]=mA;
  if(mA>p.mvMax[0])p.mvMax[0]=mA;
  if(mB<p.mvMin[1])p.mvMin[1]=mB;
  if(mB>p.mvMax[1])p.mvMax[1]=mB;
  if(++p.sincePub>=PUBLISH_PAIRS){p.sincePub=0;publish(p);}
  if(p.capturing){
    p.capSum[0]+=uint32_t(mA);p.capSum[1]+=uint32_t(mB);
    if(++p.capN>=BIAS_PAIRS){
      p.bias[0]=p.capSum[0]/float(BIAS_PAIRS);p.bias[1]=p.capSum[1]/float(BIAS_PAIRS);
      p.biasOk=p.bias[0]>1200.f&&p.bias[0]<2100.f&&p.bias[1]>1200.f&&p.bias[1]<2100.f;
      p.capturing=false;origin=uint64_t(esp_timer_get_time());
    }
    return;
  }
  p.bias[0]+=(mA-p.bias[0])*p.biasAlpha;p.bias[1]+=(mB-p.bias[1])*p.biasAlpha;
  engine.feed({deci(mA,p.bias[0],cal[0].gain.load(std::memory_order_relaxed)),deci(mB,p.bias[1],cal[1].gain.load(std::memory_order_relaxed))});
}
// Ένα πλήρες DMA frame: εντοπισμός frames που έχασε το pool και ζευγάρωμα των καναλιών.
static void onFrameBytes(Pipe& p){
  uint32_t s=0;
  if(popSeq(s)){
    if(int32_t(s-p.expectSeq)>0){
      const uint32_t lost=(s-p.expectSeq)*PAIRS_PER_FRAME;
      cLostPairs.fetch_add(lost);cDisc.fetch_add(1);p.havePending=false;
      if(!p.capturing){
        if(lost<=MAX_FILL)engine.discontinuity(lost);
        else hardRestart(p);
      }
    }
    p.expectSeq=s+1;
  }else{cSeqMissing.fetch_add(1);++p.expectSeq;}
  const adc_digi_output_data_t* r=reinterpret_cast<const adc_digi_output_data_t*>(p.acc);
  const size_t n=FRAME_BYTES/sizeof(adc_digi_output_data_t);
  for(size_t i=0;i<n;++i){
    const uint32_t ch=r[i].type2.channel,raw=r[i].type2.data;
    if(ch==uint32_t(CH_A)){if(p.havePending)cSlips.fetch_add(1);p.pendRaw=uint16_t(raw);p.havePending=true;}
    else if(ch==uint32_t(CH_B)){
      if(!p.havePending){cSlips.fetch_add(1);continue;}
      onPair(p,p.pendRaw,uint16_t(raw));p.havePending=false;
    }else cSlips.fetch_add(1);
  }
}
// Task λήψης. Διαβάζει τον DMA και τροφοδοτεί τη μηχανή. Δεν περιμένει ποτέ τον writer ή το web.
static void acqTask(void*){
  Pipe& p=P;int64_t last=esp_timer_get_time();
  while(!stopReq.load(std::memory_order_acquire)){
    uint32_t len=0;
    const esp_err_t e=adc_continuous_read(adc,rdBuf,sizeof rdBuf,&len,20);
    if(e==ESP_OK&&len){
      const int64_t now=esp_timer_get_time();cReads.fetch_add(1);
      const uint32_t gap=uint32_t(now-last);last=now;
      uint32_t m=cMaxGapUs.load(std::memory_order_relaxed);
      while(gap>m&&!cMaxGapUs.compare_exchange_weak(m,gap)){}
      size_t off=0;
      while(off<len){
        const size_t room=FRAME_BYTES-p.accLen,have=len-off,take=room<have?room:have;
        memcpy(p.acc+p.accLen,rdBuf+off,take);p.accLen+=take;off+=take;
        if(p.accLen==FRAME_BYTES){p.accLen=0;onFrameBytes(p);}
      }
    }else if(e!=ESP_ERR_TIMEOUT){cReadErr.fetch_add(1);vTaskDelay(1);}
  }
  archive.finish(engine,pq::INPUT_END);
  adc_continuous_stop(adc);adc_continuous_deinit(adc);adc=nullptr;
  task=nullptr;on.store(false,std::memory_order_release);vTaskDelete(nullptr);
}
static const char* calKey(int ch){return ch?"g2":"g1";}
// Φορτώνει τα αποθηκευμένα gains (V δικτύου ανά mV εξόδου ZMPT).
static void loadCal(){
  for(int j=0;j<2;++j){
    float g=prefsReady?prefs.getFloat(calKey(j),DEFAULT_GAIN):DEFAULT_GAIN;
    if(!(g>=0.05f&&g<=5.0f))g=DEFAULT_GAIN;
    cal[j].gain.store(g);
  }
}
// Επαναφέρει τα gains στις προεπιλογές.
static void resetCal(){
  for(int j=0;j<2;++j){cal[j].gain.store(DEFAULT_GAIN);if(prefsReady)prefs.putFloat(calKey(j),DEFAULT_GAIN);}
  gainStamp.store(millis());
}
// Βαθμονόμηση gain από μέτρηση αναφοράς (π.χ. true-RMS πολύμετρο στο ίδιο σημείο). ch: 0 ή 1.
static bool applyGain(int ch,float ref,const char*& err){
  if(ch<0||ch>1){err="BAD_CHANNEL";return false;}
  if(!on.load()){err="LIVE_OFF";return false;}
  if(webBusy()){err="EVENT_ACTIVE";return false;}
  if(!(ref>=50.0f&&ref<=400.0f)){err="REF_OUT_OF_RANGE";return false;}
  if(uint32_t(millis()-gainStamp.load())<5000u){err="WAIT_5_SECONDS";return false;}
  const Stats s=readStats();const float m=s.rmsAvg[ch];
  if(!(m>=50.0f)){err="NO_SIGNAL";return false;}
  float g=cal[ch].gain.load()*ref/m;
  if(!(g>=0.05f&&g<=5.0f)){err="GAIN_OUT_OF_RANGE";return false;}
  cal[ch].gain.store(g);gainStamp.store(millis());
  if(prefsReady)prefs.putFloat(calKey(ch),g);
  return true;
}
// Εκκινεί το live. Ο ADC και τα buffers στήνονται εδώ, ώστε τα σφάλματα να επιστρέφονται άμεσα.
static bool start(const char*& err){
  if(on.load()){err="ALREADY_RUNNING";return false;}
  if(webBusy()||softwarePreview.active){err="BUSY";return false;}
  if(!longHistory.capacity){err="NO_PSRAM_HISTORY";return false;}
  if(!endSession(pq::ABORTED)){err="WRITER_TIMEOUT";return false;}
  archive.reset();engine.reset();imported=false;
  archive.enabled=writerTask!=nullptr;archive.extraFlags=pq::LIVE_FLAG;
  loadCal();if(!lutReady)buildLut();
  if(adcInit()!=ESP_OK){err="ADC_INIT";return false;}
  seqIsr=0;fifoW=0;fifoR=0;
  cOvf=0;cLostPairs=0;cDisc=0;cSlips=0;cSeqMissing=0;cFifoOver=0;cReadErr=0;cReads=0;cRestart=0;cMaxGapUs=0;
  P=Pipe();stopReq.store(false);on.store(true);
  if(adc_continuous_start(adc)!=ESP_OK){adc_continuous_deinit(adc);adc=nullptr;on.store(false);err="ADC_START";return false;}
  if(xTaskCreatePinnedToCore(acqTask,"adc_acq",10240,nullptr,10,&task,1)!=pdPASS){
    adc_continuous_stop(adc);adc_continuous_deinit(adc);adc=nullptr;on.store(false);err="TASK_CREATE";return false;
  }
  return true;
}
// Ζητά τερματισμό. Ο task κλείνει την ομάδα, σταματά τον ADC και ελευθερώνει τον driver.
static bool stop(){
  if(!on.load())return true;
  stopReq.store(true);
  for(int i=0;i<500&&on.load();++i)delay(10);
  return !on.load();
}
// JSON κατάστασης για το web UI.
static String json(){
  const Stats s=readStats();char b[1200];
  int n=snprintf(b,sizeof b,"{\"running\":%s,\"rateHz\":%.1f,\"rateOk\":%s,\"biasOk\":%s,\"adcCal\":%s,\"ovf\":%lu,\"lostPairs\":%lu,\"disc\":%lu,\"slips\":%lu,\"seqMissing\":%lu,\"readErr\":%lu,\"restarts\":%lu,\"maxGapMs\":%.1f,\"frames\":\"%llu\",\"dropped\":\"%llu\",\"ch\":[",
   on.load()?"true":"false",s.rateHz,s.rateOk?"true":"false",s.biasOk?"true":"false",adcCalibrated?"true":"false",
   (unsigned long)cOvf.load(),(unsigned long)cLostPairs.load(),(unsigned long)cDisc.load(),(unsigned long)cSlips.load(),(unsigned long)cSeqMissing.load(),
   (unsigned long)cReadErr.load(),(unsigned long)cRestart.load(),cMaxGapUs.load()/1000.0f,(unsigned long long)s.frames,(unsigned long long)s.dropped);
  for(int j=0;j<2&&n>0&&size_t(n)<sizeof b;++j)
   n+=snprintf(b+n,sizeof b-n,"%s{\"rms\":%.2f,\"rmsAvg\":%.2f,\"bias\":%.1f,\"gain\":%.5f,\"mvMin\":%.0f,\"mvMax\":%.0f,\"clip\":%lu,\"state\":%u,\"gap\":%u}",
    j?",":"",s.rms[j],s.rmsAvg[j],s.bias[j],s.gain[j],s.mvMin[j],s.mvMax[j],(unsigned long)s.clip[j],unsigned(s.state[j]),unsigned(s.gap[j]));
  if(n>0&&size_t(n)<sizeof b)snprintf(b+n,sizeof b-n,"]}");
  return String(b);
}
// Σύνοψη στο Serial Monitor.
static void print(){
  const Stats s=readStats();
  Serial.printf("# LIVE on=%u rate=%.1f rate_ok=%u bias_ok=%u adc_cal=%u ovf=%lu lost_pairs=%lu disc=%lu slips=%lu seq_missing=%lu read_err=%lu restarts=%lu max_gap_ms=%.1f frames=%llu\n",
   unsigned(on.load()),s.rateHz,unsigned(s.rateOk),unsigned(s.biasOk),unsigned(adcCalibrated),(unsigned long)cOvf.load(),(unsigned long)cLostPairs.load(),
   (unsigned long)cDisc.load(),(unsigned long)cSlips.load(),(unsigned long)cSeqMissing.load(),(unsigned long)cReadErr.load(),(unsigned long)cRestart.load(),cMaxGapUs.load()/1000.0f,(unsigned long long)s.frames);
  for(int j=0;j<2;++j)
   Serial.printf("# CH%d rms=%.2f avg=%.2f bias_mV=%.1f gain=%.5f swing_mV=%.0f clip=%lu state=%u\n",j+1,s.rms[j],s.rmsAvg[j],s.bias[j],s.gain[j],s.mvMax[j]-s.mvMin[j],(unsigned long)s.clip[j],unsigned(s.state[j]));
}
// Δοκιμή: γράφει 2 MiB στη flash ενώ το live δειγματοληπτεί, για να μετρηθεί η πραγματική απώλεια.
static void flashTest(){
  if(!on.load()){Serial.println("ERR live_off");return;}
  if(webBusy()||!disk.mounted){Serial.println("ERR busy_or_unmounted");return;}
  const size_t bytes=2u*1024u*1024u;
  if(disk.freeBytes()<bytes+256u*1024u){Serial.println("ERR ftest_space");return;}
  static uint8_t blk[4096];for(unsigned i=0;i<sizeof blk;++i)blk[i]=uint8_t(i*131u+7u);
  const uint32_t l0=cLostPairs.load(),o0=cOvf.load(),d0=cDisc.load();cMaxGapUs.store(0);
  File f=LittleFS.open("/ftest.bin",FILE_WRITE);if(!f){Serial.println("ERR ftest_open");return;}
  bool ok=true;const uint32_t t0=millis();
  for(size_t off=0,k=0;off<bytes&&ok;off+=sizeof blk,++k){ok=f.write(blk,sizeof blk)==sizeof blk;if(k%32==31)delay(1);}
  f.close();LittleFS.remove("/ftest.bin");
  Serial.printf("# FTEST ok=%u ms=%lu lost_pairs=%lu ovf=%lu disc=%lu max_gap_ms=%.1f\n",unsigned(ok),(unsigned long)(millis()-t0),
   (unsigned long)(cLostPairs.load()-l0),(unsigned long)(cOvf.load()-o0),(unsigned long)(cDisc.load()-d0),cMaxGapUs.load()/1000.0f);
}
} // namespace live

// Εντολές Serial για live και βαθμονόμηση. Επιστρέφει true όταν η εντολή καταναλώθηκε.
static bool handleLive(const char* cmd){
  const char* err=nullptr;
  if(strcmp(cmd,"live on")==0){
    if(live::start(err)){if(prefsReady)prefs.putBool("live",true);Serial.println("OK live on");}
    else Serial.printf("ERR live_%s\n",err);
    return true;
  }
  if(strcmp(cmd,"live off")==0){
    if(!live::stop()){Serial.println("ERR live_stop_timeout");return true;}
    waitWriter(true);if(prefsReady)prefs.putBool("live",false);Serial.println("OK live off");return true;
  }
  if(strcmp(cmd,"live")==0||strcmp(cmd,"live status")==0){live::print();return true;}
  if(strcmp(cmd,"live ftest")==0){live::flashTest();return true;}
  if(strcmp(cmd,"cal reset")==0){if(webBusy())Serial.println("ERR busy");else{live::resetCal();Serial.println("OK gains reset");}return true;}
  if(strncmp(cmd,"cal gain ",9)==0){
    int ch=0;float ref=0;char extra;
    if(sscanf(cmd+9,"%d %f %c",&ch,&ref,&extra)!=2){Serial.println("ERR usage: cal gain 1|2 REF_VRMS");return true;}
    if(live::applyGain(ch-1,ref,err))Serial.println("OK gain applied; wait 5 s and verify");else Serial.printf("ERR cal_%s\n",err);
    return true;
  }
  if(live::on.load()){
    // Όσο το live τρέχει, επιτρέπονται μόνο εντολές που δεν αγγίζουν τη μηχανή ούτε προκαλούν μεγάλες στάσεις.
    if(strcmp(cmd,"h")==0||strcmp(cmd,"j")==0||strcmp(cmd,"k")==0||strcmp(cmd,"f")==0||strcmp(cmd,"l")==0
       ||strcmp(cmd,"preview status")==0||strcmp(cmd,"replaycal status")==0
       ||strncmp(cmd,"wifi ",5)==0||strncmp(cmd,"d ",2)==0)return false;
    Serial.println("ERR live_active (use: live off)");return true;
  }
  return false;
}

// ============================================================================
// 15.1d | SOFTWARE PREVIEW (synthetic only)
// ============================================================================
static bool storageBusy(){return webBusy();}
// All preview state and HTTP/serial commands run on the application task.
static bool startSoftwarePreview(){
 if(webBusy()||live::on.load())return false;
 if(!softwarePreview.start(engine,uint64_t(esp_timer_get_time())))return false;
 imported=false;running=true;return true;
}
static void stopSoftwarePreview(){
 if(!softwarePreview.active)return;
 softwarePreview.stop(engine);running=false;
}
static void serviceSoftwarePreview(){
 if(softwarePreview.active)softwarePreview.advance(engine,uint64_t(esp_timer_get_time()));
}
static String softwarePreviewJson(){
 String j="{\"active\":";j+=softwarePreview.active?"true":"false";
 j+=",\"source\":\"SYNTHETIC_ONLY\",\"session\":";j+=u64Json(softwarePreview.session);
 j+=",\"frames\":";j+=u64Json(softwarePreview.active?engine.n:0);
 j+=",\"lagPairs\":";j+=u64Json(softwarePreview.active?softwarePreview.lag(engine,uint64_t(esp_timer_get_time())):0);
 j+=",\"rms\":[";
 for(unsigned k=0;k<2;++k){if(k)j+=",";if(softwarePreview.active&&engine.n>=pq::WIN&&engine.c[k].count==pq::WIN)j+=String(engine.c[k].rms,3);else j+="null";}
 j+="]}";return j;
}

// ============================================================================
// 15.2 | WORKER TASK & ARCHIVE CONTROL
// ============================================================================

// Καταναλώνει τις εντολές της ουράς στο ξεχωριστό task.
static void writeTask(void*){for(;;){if(!writer.consume())delay(1);}}
// Προωθεί κάθε αναλυμένο ζεύγος στη διαχείριση αρχειοθέτησης.
static void recordFrame(const pq::Engine&,pq::Frame f){archive.frame(engine,f,imported?input.origin:(live::on.load()?live::origin:0),imported);}
// Προωθεί κάθε συμβάν στην ενεργή ομάδα.
static void recordEvent(const pq::Event& e){archive.event(e);}
// Offline replay/simulation can slow down without altering the recorded sample timestamps.
// This wait is OUTSIDE the analysis observer and is not a real-time acquisition design.
// Περιμένει τον writer κατά την offline επεξεργασία με έλεγχο timeout.
static bool waitWriter(bool all){uint32_t t=millis();while(all?writer.busy.load():(writer.held.load()||writer.pending()>=20)){
 if(millis()-t>120000u){++writerTimeouts;return false;}delay(1);
 }return true;}
// Εμφανίζει μετρητές και κατάσταση αποθήκευσης στο Serial Monitor.
static void archiveStatus(){bool busy=storageBusy();Serial.printf("# ARCHIVE enabled=%u mounted=%u active=%u busy=%u groups=%llu committed=%llu errors=%llu missed=%llu overflows=%llu pending=%u highwater=%lu history_skipped=%llu rearms=%llu reason=%u id=%u free=%lu\n",unsigned(archive.enabled),unsigned(disk.mounted),unsigned(archive.active.load()),unsigned(busy),(unsigned long long)archive.groups.load(),(unsigned long long)writer.committed.load(),(unsigned long long)writer.errors.load(),(unsigned long long)archive.missed.load(),(unsigned long long)archive.overflows.load(),writer.pending(),(unsigned long)writer.highWater.load(),(unsigned long long)archive.historySkipped.load(),(unsigned long long)archive.rearms.load(),unsigned(writer.lastReason.load()),busy?0:disk.id,(unsigned long)(busy?0:disk.freeBytes()));}
// Παρουσιάζει τα διαθέσιμα αρχεία χωρίς να τα τροποποιεί.
static void listArchives(){
 if(storageBusy()){Serial.println("ERR storage_busy");return;}
 if(!disk.mounted){Serial.println("ERR flash_not_mounted");return;}
 File root=LittleFS.open("/");if(!root){Serial.println("ERR list_failed");return;}
 for(File f=root.openNextFile();f;f=root.openNextFile()){if(!f.isDirectory())Serial.printf("%s,%lu\n",f.name(),(unsigned long)f.size());f.close();}
 root.close();Serial.println("# END_FILES");
}
// Εξάγει επιλεγμένο τμήμα αρχείου μέσω της σειριακής σύνδεσης.
static void download(unsigned id,unsigned long off,unsigned long count){
 if(storageBusy()){Serial.println("ERR storage_busy");return;}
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
  Serial.println("\nVoltScope S3 v1.6-rc7-live -- LIVE ADC / SYNTHETIC / RECORDED DATA REPLAY");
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
  Serial.println("mem baseline / mem check = idle heap and PSRAM integrity/deltas");
  Serial.println("hw nvs write / hw nvs read / hw psram = isolated hardware diagnostics");
  Serial.println("preview start / preview stop / preview status = continuous synthetic preview, no archive");
  Serial.println("live on/off/status = ZMPT101B x2 via ADC1 DMA (archives events); live ftest = 2 MiB flash write while sampling");
  Serial.println("cal gain 1|2 REF_VRMS = live gain from a reference meter; cal reset");
  Serial.println("v=isolated synthetic self-test, no archive writes (idle only)");
  Serial.println("8=configured demo; 9=repeated outage during recovery");
  Serial.println("t=two independent groups; check free space first");
  Serial.println("d ID OFFSET COUNT=download binary chunk (max 2048), m FORMAT=erase event filesystem");
  Serial.println("CSV: time_us,ch1_V,ch2_V (100 us grid, signed centered values)");
  Serial.println("replaycal status | replaycal set CH GAIN OFFSET | replaycal reset (CSV only, NVS)");
}
// Εμφανίζει βασική κατάσταση και μετρητές της συνεδρίας.
static void printStatus(){
  Serial.printf("# mode=%s active=%u frames=%llu events=%lu dropped=%llu origin_us=%llu\n",
    softwarePreview.active?"SYNTHETIC_PREVIEW":(imported?"REPLAY":"SIMULATION"),unsigned(input.active||running),(unsigned long long)engine.n,(unsigned long)engine.ne,(unsigned long long)engine.dropped,
    (unsigned long long)(imported?input.origin:0));
}
// Εμφανίζει μέγεθος, δείκτες και κατάσταση του ring.
static void printHistoryStatus(){
  Serial.printf("# HISTORY capacity=%lu count=%lu first=%llu next=%llu frozen=%u bytes=%lu origin_us=%llu\n",
    (unsigned long)longHistory.capacity,(unsigned long)longHistory.count,
    (unsigned long long)longHistory.first(),(unsigned long long)longHistory.next,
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
static void printEvent(unsigned ch,uint8_t kind,uint64_t start,uint64_t end,float extreme,bool open){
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
    int64_t t=(int64_t(engine.traceFirst)-int64_t(engine.triggerAt)+int64_t(i))*pq::DT_US;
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
  if(!endSession(pq::ABORTED))return;archive.reset();archive.extraFlags=0; imported=false;running=true;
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
 if(!endSession(pq::ABORTED))return;archive.reset();archive.extraFlags=0;engine.reset();imported=false;running=true;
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
// Compare idle snapshots after synthetic/replay sessions; no electrical I/O.
struct MemoryMark {size_t ram,ramLargest,psram,psramLargest;};
static MemoryMark memoryBaseline{};
static bool memoryBaselineSet=false;
static void memoryCheck(bool baseline){
 if(webBusy()){Serial.println("ERR busy_memory_check");return;}
 bool integrity=heap_caps_check_integrity_all(false);
 constexpr uint32_t internal=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
 MemoryMark m{heap_caps_get_free_size(internal),heap_caps_get_largest_free_block(internal),heap_caps_get_free_size(MALLOC_CAP_SPIRAM),heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM)};
 if(baseline){memoryBaseline=m;memoryBaselineSet=true;}
 Serial.printf("# MEMORY integrity=%u ram=%lu largest=%lu psram=%lu psram_largest=%lu\n",unsigned(integrity),(unsigned long)m.ram,(unsigned long)m.ramLargest,(unsigned long)m.psram,(unsigned long)m.psramLargest);
 if(memoryBaselineSet)Serial.printf("# MEMORY_DELTA ram=%lld largest=%lld psram=%lld psram_largest=%lld\n",(long long)m.ram-(long long)memoryBaseline.ram,(long long)m.ramLargest-(long long)memoryBaseline.ramLargest,(long long)m.psram-(long long)memoryBaseline.psram,(long long)m.psramLargest-(long long)memoryBaseline.psramLargest);
 else Serial.println("# MEMORY no baseline");
}
// Isolated hardware diagnostics: never access calibration keys or archive files.
static void hardwareNvs(bool write){
 if(webBusy()){Serial.println("ERR busy_hw_nvs");return;}
 Preferences test;
 if(!test.begin("vs_rc6test",!write)){Serial.println("HW_NVS FAIL open");return;}
 uint32_t data[4]={0x56533636u,0x1234abcdu,0,0};
 bool ok=true;
 if(write){
  data[2]=esp_random();data[3]=data[0]^data[1]^data[2]^0xa55aa55au;
  ok=test.putBytes("probe",data,sizeof data)==sizeof data;
 }
 uint32_t got[4]={};
 ok=ok&&test.getBytesLength("probe")==sizeof got&&test.getBytes("probe",got,sizeof got)==sizeof got;
 ok=ok&&got[0]==0x56533636u&&got[1]==0x1234abcdu&&got[3]==(got[0]^got[1]^got[2]^0xa55aa55au);
 if(write)ok=ok&&memcmp(data,got,sizeof data)==0;
 test.end();
 Serial.printf("HW_NVS %s operation=%s token=%08lx\n",ok?"PASS":"FAIL",write?"write_read":"read",(unsigned long)got[2]);
}
static void hardwarePsram(){
 if(webBusy()){Serial.println("ERR busy_hw_psram");return;}
 constexpr size_t n=64*1024;
 constexpr uint32_t caps=MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT;
 if(heap_caps_get_total_size(caps)==0){Serial.println("HW_PSRAM FAIL not_available");return;}
 const size_t before=heap_caps_get_free_size(caps);
 bool ok=heap_caps_check_integrity_all(false);unsigned done=0;
 for(unsigned round=0;ok&&round<8;++round){
  auto* p=static_cast<uint8_t*>(heap_caps_malloc(n,caps));
  if(!p){ok=false;break;}
  volatile uint8_t* v=p;
  for(size_t i=0;i<n;++i)v[i]=uint8_t(i^(i>>8)^(round*37u));
  for(size_t i=0;i<n;++i)if(v[i]!=uint8_t(i^(i>>8)^(round*37u))){ok=false;break;}
  heap_caps_free(p);++done;delay(1);
 }
 ok=ok&&heap_caps_check_integrity_all(false);
 const size_t after=heap_caps_get_free_size(caps);
 Serial.printf("HW_PSRAM %s rounds=%u bytes_per_round=%lu free_before=%lu free_after=%lu delta=%lld\n",ok?"PASS":"FAIL",done,(unsigned long)n,(unsigned long)before,(unsigned long)after,(long long)after-(long long)before);
}

static void handle(const char* cmd){
  if(!*cmd)return;
  if(handleLive(cmd))return;
  if(strcmp(cmd,"preview status")==0){Serial.println(softwarePreviewJson());return;}
  if(strcmp(cmd,"preview start")==0){Serial.println(startSoftwarePreview()?"OK synthetic_preview_started":"ERR preview_busy");return;}
  if(strcmp(cmd,"preview stop")==0){stopSoftwarePreview();Serial.println("OK synthetic_preview_stopped");return;}
  if(softwarePreview.active){
   if(strcmp(cmd,"q")==0){stopSoftwarePreview();Serial.println("OK synthetic_preview_stopped");return;}
   if(strcmp(cmd,"s")&&strcmp(cmd,"j")&&strcmp(cmd,"h")&&strcmp(cmd,"p")&&strcmp(cmd,"f")){Serial.println("ERR stop_preview_first");return;}
  }
  if(strcmp(cmd,"hw nvs write")==0){hardwareNvs(true);return;}
  if(strcmp(cmd,"hw nvs read")==0){hardwareNvs(false);return;}
  if(strcmp(cmd,"hw psram")==0){hardwarePsram();return;}
  if(strcmp(cmd,"mem baseline")==0){memoryCheck(true);return;}
  if(strcmp(cmd,"mem check")==0){memoryCheck(false);return;}
  if(strcmp(cmd,"h")==0){menu();return;}
  if(strcmp(cmd,"j")==0){Serial.println(diagnosticsJson());return;}
  if(strcmp(cmd,"replaycal status")==0){
    Serial.printf("# replaycal ready=%u schema=%lu revision=%llu\n",unsigned(replayCalReady),(unsigned long)input.profile.schema,(unsigned long long)input.profile.revision);
    for(unsigned j=0;j<2;++j)Serial.printf("# replaycal CH%u gain=%.17g offset=%.17g\n",j+1,input.profile.channels[j].gain,input.profile.channels[j].offset);return;
  }
  if(strcmp(cmd,"replaycal reset")==0){if(webBusy()){Serial.println("ERR busy");return;}if(!replayCalReady){Serial.println("ERR replaycal_nvs_unavailable");return;}auto next=input.profile;if(!next.resetNext()||!persistReplayCal(next))Serial.println("ERR replaycal_save");else Serial.println("OK replaycal reset saved");return;}
  if(strncmp(cmd,"replaycal set ",14)==0){
    if(webBusy()){Serial.println("ERR busy");return;}
    if(!replayCalReady){Serial.println("ERR replaycal_nvs_unavailable");return;}auto next=input.profile;int ch=0;double g=0,o=0;char extra;
    if(sscanf(cmd+14,"%d %lf %lf %c",&ch,&g,&o,&extra)!=3||ch<1||ch>2||!next.next(unsigned(ch-1),g,o))Serial.println("ERR replaycal_invalid");
    else if(!persistReplayCal(next))Serial.println("ERR replaycal_save");else Serial.println("OK replaycal saved (next CSV session only)");return;
  }
  if(strcmp(cmd,"v")==0){selfTest();return;}
  if(strcmp(cmd,"k")==0){auto st=clockService.stamp();Serial.printf("# CLOCK utc=%lu flags=%lu last_sync=%lu ntp=%u online=%u\n",(unsigned long)st.seconds,(unsigned long)st.flags,(unsigned long)clockService.last(),unsigned(clockService.ntpRequested()),unsigned(clockService.online()));return;}
  if(strcmp(cmd,"s")==0){printStatus();printHistoryStatus();return;}
  if(strcmp(cmd,"p")==0){printHistoryStatus();return;}
  if(strcmp(cmd,"q")==0){if(endSession(pq::ABORTED))Serial.println("ABORTED partial data retained");return;}
  if(strcmp(cmd,"i")==0){if(!replayCalReady){Serial.println("ERR replaycal_nvs_unavailable");return;}if(!endSession(pq::ABORTED))return;archive.reset();archive.extraFlags=0;input.begin();archive.replayProfile=input.sessionProfile;imported=true;if(input.calibrated()){archive.extraFlags|=pq::REPLAY_CAL_FLAG;Serial.printf("# replaycal CH1=%.17g,%.17g CH2=%.17g,%.17g\n",input.sessionProfile.channels[0].gain,input.sessionProfile.channels[0].offset,input.sessionProfile.channels[1].gain,input.sessionProfile.channels[1].offset);}Serial.println("READY");return;}
  if(strcmp(cmd,"x")==0){if(!input.active){Serial.println("ERR not_importing");return;}if(endSession(pq::INPUT_END))Serial.println("DONE");return;}
  if(input.active){
    if(strcmp(cmd,"time_us,ch1_V,ch2_V")==0&&engine.n==0){Serial.println("HEADER_OK");return;}
    if(!waitWriter(false)){Serial.println("ERR writer_timeout");return;}
    if(!archive.attempted&&writer.busy.load()&&!waitWriter(true)){Serial.println("ERR writer_timeout");return;}
    const char* err=input.row(cmd);
    if(err){++rejectedRows;Serial.printf("ERR %s frame=%llu\n",err,(unsigned long long)engine.n);}
    else Serial.printf("OK %llu\n",(unsigned long long)engine.n);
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
 bool busy=storageBusy();String j="{\"settings\":";j+=settingsJson();j+=",\"busy\":";j+=busy?"true":"false";j+=",\"mounted\":";j+=disk.mounted?"true":"false";
 j+=",\"free\":";if(busy||!disk.mounted)j+="null";else j+=String((unsigned long)disk.freeBytes());
 j+=",\"total\":";if(busy||!disk.mounted)j+="null";else j+=String((unsigned long)LittleFS.totalBytes());
 j+=",\"quota\":";j+=String(disk.quota.load());
 j+=",\"completedFiles\":";j+=String(busy?-1:disk.completedCount());
 j+=",\"minimumBytes\":";j+=String((unsigned long)storageMinimum());
 j+=",\"storageState\":\"";j+=busy?"BUSY":storageLabel(disk.admission(storageMinimum()));j+="\"";
 j+=",\"storageLast\":\"";j+=storageLabel(disk.lastIssue.load());j+="\"";
 j+=",\"committed\":";j+=u64Json(writer.committed.load());j+=",\"errors\":";j+=u64Json(writer.errors.load());j+=",\"missed\":";j+=u64Json(archive.missed.load());j+=",\"overflows\":";j+=u64Json(archive.overflows.load());j+=",\"preview\":";j+=softwarePreviewJson();j+="}";web.send(200,"application/json",j);
}
// Ελέγχει αν το όνομα αντιστοιχεί στην επιτρεπόμενη μορφή αρχείου.
static bool archiveName(const String& n){return pq::storedArchiveName(n.c_str(),false)||pq::storedArchiveName(n.c_str(),true);}
// Μετρά ημιτελή αρχεία όταν το filesystem είναι διαθέσιμο.
static int countPartials(){
 if(!disk.mounted||storageBusy())return -1;
 File root=LittleFS.open("/");if(!root)return -1;
 int n=0;for(File f=root.openNextFile();f;f=root.openNextFile()){
  String name=f.name();if(name.startsWith("/"))name.remove(0,1);
  if(!f.isDirectory()&&archiveName(name)&&name.endsWith(".part"))++n;
  f.close();
 }root.close();return n;
}
// Συγκεντρώνει τους διαγνωστικούς μετρητές σε JSON.
static String u64Json(uint64_t value){char b[24];snprintf(b,sizeof b,"\"%llu\"",(unsigned long long)value);return String(b);}
static String diagnosticsJson(){
 String j="{\"reset\":\"";j+=resetLabel();j+="\",\"resetCode\":";j+=String(int(resetReason));
 j+=",\"uptimeSec\":";j+=u64Json(uint64_t(esp_timer_get_time()/1000000));
 j+=",\"heapFree\":";j+=String((unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
 j+=",\"heapMin\":";j+=String((unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
 j+=",\"psramFree\":";j+=String((unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
 j+=",\"psramMin\":";j+=String((unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));
 j+=",\"psramLargest\":";j+=String((unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
 j+=",\"heapLargest\":";j+=String((unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
 j+=",\"replayCalReady\":";j+=(replayCalReady?"true":"false");
 j+=",\"replayCalRevision\":";j+=u64Json(input.profile.revision);
 j+=",\"queuePending\":";j+=String(writer.pending());j+=",\"queueHighWater\":";j+=String(writer.highWater.load());
 j+=",\"writerTimeouts\":";j+=u64Json(writerTimeouts);
 j+=",\"rejectedRows\":";j+=u64Json(rejectedRows);
 j+=",\"historySkipped\":";j+=u64Json(archive.historySkipped.load());
 j+=",\"rearms\":";j+=u64Json(archive.rearms.load());
 j+=",\"frames\":";j+=(u64Json(live::on.load()?live::readStats().frames:engine.n));
 j+=",\"previewDropped\":";j+=(u64Json(live::on.load()?live::readStats().dropped:engine.dropped));
 j+=",\"bootPartials\":";j+=String(bootPartials);
 j+=",\"partials\":";j+=String(storageBusy()?-1:countPartials());
 j+=",\"storageDenied\":";j+=String(disk.denied.load());
 j+=",\"storageLast\":\"";j+=storageLabel(disk.lastIssue.load());j+="\"";
 j+=",\"lastMinimumBytes\":";j+=String(disk.lastMinimum.load());
 j+=",\"writerErrors\":";j+=u64Json(writer.errors.load());
 j+=",\"missed\":";j+=u64Json(archive.missed.load());
 j+=",\"overflows\":";j+=u64Json(archive.overflows.load());
 j+="}";return j;
}
// Απορρίπτει πρόσβαση στη Flash όταν είναι απασχολημένη ή μη διαθέσιμη.
static bool idleFS(){if(storageBusy()){web.send(409,"text/plain","Busy: finish the session first");return false;}if(!disk.mounted){web.send(503,"text/plain","LittleFS not mounted");return false;}return true;}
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
// CSV-only profile API. Both channels commit in a single NVS blob/revision.
static String replayCalJson(){
 const auto& p=input.profile;char b[320];
 snprintf(b,sizeof b,"{\"ready\":%s,\"schema\":%lu,\"revision\":\"%llu\",\"coeff\":[%.17g,%.17g,%.17g,%.17g]}",replayCalReady?"true":"false",(unsigned long)p.schema,(unsigned long long)p.revision,p.channels[0].gain,p.channels[0].offset,p.channels[1].gain,p.channels[1].offset);
 return String(b);
}
static bool replayCalNumber(const char* key,double& v){
 if(!web.hasArg(key))return false;String a=web.arg(key);if(!a.length()||a.length()>40)return false;
 const char* p=a.c_str();for(const char* q=p;*q;++q)if(!((*q>='0'&&*q<='9')||*q=='+'||*q=='-'||*q=='.'||*q=='e'||*q=='E'))return false;
 char* end=nullptr;errno=0;v=strtod(p,&end);return end!=p&&!*end&&!errno&&std::isfinite(v);
}
// Αρχικοποιεί το τοπικό AP και τις διαδρομές του web server.
static void startWeb(){
 WiFi.persistent(false);WiFi.mode(WIFI_AP);
 if(!WiFi.softAP("VoltScope-S3")){Serial.println("# Web AP failed");return;}
 Serial.println("# Wi-Fi SSID: VoltScope-S3 (open test AP; Web PIN 12134)");Serial.print("# Web URL: http://");Serial.println(WiFi.softAPIP());
 const char* headers[]={"X-VoltScope","X-VoltScope-Pin"};web.collectHeaders(headers,2);
 route("/",HTTP_GET,[]{web.send_P(200,"text/html; charset=utf-8",PAGE);});
 route("/api/status",HTTP_GET,webStatus);
 route("/api/preview",HTTP_GET,[]{web.send(200,"application/json",softwarePreviewJson());});
 route("/api/preview/start",HTTP_POST,[]{
  if(!localPost())return;
  if(!startSoftwarePreview()){web.send(409,"text/plain","Busy: finish session first");return;}
  web.send(200,"application/json",softwarePreviewJson());
 });
 route("/api/preview/stop",HTTP_POST,[]{
  if(!localPost())return;stopSoftwarePreview();web.send(200,"application/json",softwarePreviewJson());
 });
 route("/api/diagnostics",HTTP_GET,[]{web.send(200,"application/json",diagnosticsJson());});
 route("/api/replaycal",HTTP_GET,[]{web.send(200,"application/json",replayCalJson());});
 route("/api/replaycal",HTTP_POST,[]{
  if(!localPost())return;
  if(webBusy()){web.send(409,"text/plain","CSV session busy");return;}
  if(!replayCalReady){web.send(503,"text/plain","NVS calibration unavailable");return;}
  char rev[24];snprintf(rev,sizeof rev,"%llu",(unsigned long long)input.profile.revision);
  if(web.arg("revision")!=rev){web.send(409,"text/plain","Calibration revision changed; reload profile");return;}
  auto next=input.profile;double g1,o1,g2,o2;
  if(next.revision==UINT64_MAX||!replayCalNumber("g1",g1)||!replayCalNumber("o1",o1)||!replayCalNumber("g2",g2)||!replayCalNumber("o2",o2)||!next.channels[0].set(g1,o1)||!next.channels[1].set(g2,o2)){web.send(400,"text/plain","Invalid CSV calibration");return;}
  ++next.revision;if(!persistReplayCal(next)){web.send(500,"text/plain","Calibration NVS verification failed");return;}
  web.send(200,"application/json",replayCalJson());
 });
 route("/api/settings",HTTP_POST,[]{
  if(!localPost())return;
  if(live::on.load()){web.send(409,"text/plain","Stop live first");return;}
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
  if(live::on.load()){web.send(409,"text/plain","Stop live first");return;}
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
 route("/api/live",HTTP_GET,[]{web.send(200,"application/json",live::json());});
 route("/api/live/start",HTTP_POST,[]{
  if(!localPost())return;
  const char* err=nullptr;
  if(!live::start(err)){web.send(409,"text/plain",err);return;}
  if(prefsReady)prefs.putBool("live",true);
  web.send(200,"application/json",live::json());
 });
 route("/api/live/stop",HTTP_POST,[]{
  if(!localPost())return;
  if(!live::stop()){web.send(500,"text/plain","STOP_TIMEOUT");return;}
  waitWriter(true);if(prefsReady)prefs.putBool("live",false);
  web.send(200,"application/json",live::json());
 });
 route("/api/cal/gain",HTTP_POST,[]{
  if(!localPost())return;
  const String r=web.arg("ref");const int ch=web.arg("ch").toInt();
  if(!r.length()||r.length()>8){web.send(400,"text/plain","BAD_REF");return;}
  for(unsigned i=0;i<r.length();++i)if(!((r[i]>='0'&&r[i]<='9')||r[i]=='.')){web.send(400,"text/plain","BAD_REF");return;}
  const char* err=nullptr;
  if(!live::applyGain(ch-1,r.toFloat(),err)){web.send(409,"text/plain",err);return;}
  web.send(200,"application/json",live::json());
 });
 route("/api/cal/reset",HTTP_POST,[]{
  if(!localPost())return;
  if(webBusy()){web.send(409,"text/plain","EVENT_ACTIVE");return;}
  live::resetCal();web.send(200,"application/json",live::json());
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
  replayCalReady=loadReplayCal();if(!replayCalReady)Serial.println("# WARNING: invalid/unavailable NVS replay calibration; CSV disabled");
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
  // Το live ξεκινά μετά από reset ΜΟΝΟ αν έχει δοθεί ρητά "live on" (NVS key "live"). Προεπιλογή: ανενεργό.
  if(prefsReady&&prefs.getBool("live",false)){const char* err=nullptr;if(!live::start(err))Serial.printf("# LIVE autostart failed: %s\n",err);}
  startWeb();menu();printHistoryStatus();archiveStatus();Serial.println("# Ready; select a scenario or import CSV.");
}
// Εξυπηρετεί HTTP, συνθετικά demo και τη σειριακή είσοδο.
void loop(){
  webPoll();
  serviceSoftwarePreview();
  if(demoPending){demoPending=false;bool was=archive.enabled;archive.enabled=true;execute(8);archive.enabled=was;}
  unsigned serialBudget=1024;
  while(serialBudget--&&Serial.available()){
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
