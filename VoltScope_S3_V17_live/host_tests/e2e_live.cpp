#include "sketch.cpp"
#include <fstream>
#include <thread>
#include <chrono>
#include <atomic>
MemFs g_fs; std::map<std::string,std::vector<uint8_t>> g_nvs; std::map<std::string,std::function<void()>> g_routes; std::map<std::string,std::string> g_args,g_headers; int g_code=0; std::string g_body,g_serial;
SerialClass Serial; LittleFSClass LittleFS; WiFiClass WiFi; std::atomic<int64_t> g_us{1000000};
uint32_t millis(){return uint32_t(g_us.load()/1000);} void delay(uint32_t ms){std::this_thread::sleep_for(std::chrono::milliseconds(ms?ms:1));} void delayMicroseconds(uint32_t){} int64_t esp_timer_get_time(){return g_us.load();}
esp_reset_reason_t esp_reset_reason(){return ESP_RST_POWERON;} uint32_t esp_random(){return 4;}
void* heap_caps_realloc(void*p,size_t n,uint32_t){return realloc(p,n);} void* heap_caps_malloc(size_t n,uint32_t){return malloc(n);} void heap_caps_free(void*p){free(p);}
size_t heap_caps_get_free_size(uint32_t){return 1<<20;} size_t heap_caps_get_minimum_free_size(uint32_t){return 1<<19;} size_t heap_caps_get_largest_free_block(uint32_t){return 1<<18;} size_t heap_caps_get_total_size(uint32_t){return 8<<20;} bool heap_caps_check_integrity_all(bool){return true;}
void esp_sntp_stop(){} void sntp_set_time_sync_notification_cb(void(*)(struct timeval*)){} void configTime(long,int,const char*,const char*){}
static std::thread g_acq; 
int xTaskCreatePinnedToCore(void(*fn)(void*),const char* name,uint32_t,void*,int,TaskHandle_t*h,int){
  if(h)*h=(TaskHandle_t)1;
  if(!strcmp(name,"adc_acq")){ if(g_acq.joinable())g_acq.join(); g_acq=std::thread([fn]{fn(nullptr);}); }   // ο task λήψης τρέχει πραγματικά σε νήμα
  return 1; }
void vTaskDelay(int){std::this_thread::sleep_for(std::chrono::milliseconds(1));} void vTaskDelete(TaskHandle_t){}
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t*,adc_cali_handle_t*){return 1;}
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t,int,int*){return 1;} esp_err_t adc_cali_delete_scheme_curve_fitting(adc_cali_handle_t){return 0;}
esp_err_t adc_continuous_new_handle(const adc_continuous_handle_cfg_t*,adc_continuous_handle_t*h){*h=(adc_continuous_handle_t)1;return 0;} esp_err_t adc_continuous_config(adc_continuous_handle_t,const adc_continuous_config_t*){return 0;}
esp_err_t adc_continuous_register_event_callbacks(adc_continuous_handle_t,const adc_continuous_evt_cbs_t*,void*){return 0;}
esp_err_t adc_continuous_start(adc_continuous_handle_t){return 0;} esp_err_t adc_continuous_stop(adc_continuous_handle_t){return 0;} esp_err_t adc_continuous_deinit(adc_continuous_handle_t){return 0;}
esp_err_t adc_continuous_read(adc_continuous_handle_t,uint8_t*,uint32_t,uint32_t*len,uint32_t){*len=0;std::this_thread::sleep_for(std::chrono::milliseconds(2));return ESP_ERR_TIMEOUT;}
static uint32_t phase=0;
static void deliver(bool b0=false){
  using namespace live; auto* r=reinterpret_cast<adc_digi_output_data_t*>(P.acc);
  auto raw=[](double mv){int v=int(lround(mv*4095.0/3100.0));return uint32_t(v<0?0:v>4095?4095:v);};
  for(uint32_t i=0;i<PAIRS_PER_FRAME;++i,++phase){double sn=sin(6.283185307179586*(phase%200)/200.0);
    r[2*i].val=0;r[2*i].type2.channel=0;r[2*i].type2.data=raw(1650+650.6*sn);
    r[2*i+1].val=0;r[2*i+1].type2.channel=1;r[2*i+1].type2.data=b0?raw(1650):raw(1650+650.6*sn);}
  onFrameDone(nullptr,nullptr,nullptr); g_us+=20000; P.accLen=0; onFrameBytes(P);
  while(writer.consume()){}
}
static void post(const char*path,std::map<std::string,std::string> a={}){g_args=a;g_headers={{"X-VoltScope","1"},{"X-VoltScope-Pin","12134"}};g_code=0;g_body.clear();g_routes[std::string("POST ")+path]();}
static void get(const char*path){g_args={};g_headers={{"X-VoltScope","1"},{"X-VoltScope-Pin","12134"}};g_code=0;g_body.clear();g_routes[std::string("GET ")+path]();}
static void dump(const char*f,const std::string&s){std::ofstream o(f);o<<s;}
int main(int argc,char**argv){
  int fails=0; auto CHECK=[&](bool c,const char*m){if(!c){printf("FAIL: %s\n",m);++fails;}};
  if(argc>1&&!strcmp(argv[1],"autostart")){ bool t=true; g_nvs["live"].assign((uint8_t*)&t,(uint8_t*)&t+1); setup(); CHECK(live::on.load(),"autostart after reset when NVS live=1"); CHECK(archive.enabled,"archive enabled"); handleLive("live off"); CHECK(!live::on.load(),"stop after autostart"); if(g_acq.joinable())g_acq.join(); printf(fails?"AUTOSTART FAILED\n":"AUTOSTART OK\n"); return fails!=0; }
  setup();
  CHECK(!live::on.load(),"live OFF by default after boot"); CHECK(g_routes.count("GET /api/live")&&g_routes.count("POST /api/live/start")&&g_routes.count("POST /api/cal/gain"),"live routes registered");
  // 1) εκκίνηση μέσω web
  get("/api/live"); dump("/tmp/live0.json",g_body); CHECK(g_code==200,"GET /api/live");
  post("/api/live/start"); CHECK(g_code==200&&live::on.load(),"POST /api/live/start"); CHECK(archive.enabled&&archive.extraFlags==pq::LIVE_FLAG,"archive live flags");
  CHECK(!startSoftwarePreview(),"preview refused while live"); post("/api/settings",{{"pre","30"},{"post","30"},{"duration","300"}}); CHECK(g_code==409,"settings refused while live");
  post("/api/demo"); CHECK(g_code==409,"demo refused while live"); g_serial.clear(); handle("0"); CHECK(g_serial.find("ERR live_active")!=std::string::npos,"replay command refused while live");
  g_serial.clear(); handle("live on"); CHECK(g_serial.find("ERR live_ALREADY_RUNNING")!=std::string::npos,"double start refused");
  for(int i=0;i<50;++i)deliver(); for(int i=0;i<2000;++i)deliver();
  CHECK(!engine.triggered&&archive.groups.load()==0,"no false trigger in normal operation");
  get("/api/status"); dump("/tmp/status.json",g_body); CHECK(g_code==200,"status ok"); get("/api/diagnostics"); dump("/tmp/diag.json",g_body); CHECK(g_code==200,"diagnostics ok");
  get("/api/live"); dump("/tmp/live1.json",g_body);
  // 2) βαθμονόμηση μέσω web: το "πολύμετρο" δείχνει 235 V
  post("/api/cal/gain",{{"ch","1"},{"ref","235"}}); CHECK(g_code==200,"cal gain ok"); CHECK(fabs(live::cal[0].gain.load()-0.5*235/230.0)<0.01,"gain updated"); float gsaved; CHECK(g_nvs.count("g1")&&memcpy(&gsaved,g_nvs["g1"].data(),4)&&fabs(gsaved-live::cal[0].gain.load())<1e-6,"gain persisted in NVS");
  post("/api/cal/gain",{{"ch","1"},{"ref","235"}}); CHECK(g_code==409,"second calibration within 5 s refused");
  post("/api/cal/gain",{{"ch","1"},{"ref","abc"}}); CHECK(g_code==400,"bad ref rejected");
  g_us+=6000000; post("/api/cal/reset"); CHECK(g_code==200&&fabs(live::cal[0].gain.load()-0.5)<1e-6,"gain reset");
  for(int i=0;i<150;++i)deliver();
  // 3) διακοπή του CH2 με 3 χαμένα frames στη μέση
  for(int i=0;i<150;++i){ if(i==75){for(int k=0;k<3;++k)live::onPoolOverflow(nullptr,nullptr,nullptr);} deliver(true);}
  CHECK(engine.triggered,"outage triggers"); CHECK(archive.groups.load()==1,"group started");
  get("/api/status"); dump("/tmp/status_busy.json",g_body); CHECK(g_code==200,"status during event");
  post("/api/cal/gain",{{"ch","1"},{"ref","230"}}); CHECK(g_code==409,"calibration refused during event");
  for(int i=0;i<1700;++i)deliver(); for(int i=0;i<20;++i)deliver();
  CHECK(writer.committed.load()==1&&writer.errors.load()==0,"one archive committed, no errors"); CHECK(g_fs.count("/e0001.pqe")==1,"file finalized");
  CHECK(live::cLostPairs.load()==600&&live::cDisc.load()==1,"lost frames accounted");
  if(g_fs.count("/e0001.pqe")){auto&v=*g_fs["/e0001.pqe"];std::ofstream o("/tmp/e0001.pqe",std::ios::binary);o.write((const char*)v.data(),v.size());printf("archive bytes: %zu\n",v.size());}
  get("/api/files"); dump("/tmp/files.json",g_body); CHECK(g_code==200,"files list");
  get("/api/diagnostics"); dump("/tmp/diag2.json",g_body);
  // 4) τερματισμός από το web (ο task λήψης τρέχει σε νήμα) και επανεκκίνηση
  post("/api/live/stop"); CHECK(g_code==200&&!live::on.load(),"stop via web"); CHECK(g_nvs.count("live")&&g_nvs["live"][0]==0,"live pref cleared");
  CHECK(!(g_serial.empty()),"serial output captured"); handle("live status"); 
  post("/api/live/start"); CHECK(g_code==200&&live::on.load(),"restart after stop"); post("/api/live/stop"); CHECK(!live::on.load(),"second stop");
  if(g_acq.joinable())g_acq.join();
  printf(fails?"E2E RC7 FAILED (%d)\n":"E2E RC7 C++ PART OK\n",fails); return fails!=0;
}
