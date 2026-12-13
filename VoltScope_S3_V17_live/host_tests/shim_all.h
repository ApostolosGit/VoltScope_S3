#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <string>
#include <functional>
#include <sys/time.h>
#define PROGMEM
#define IRAM_ATTR
#define FILE_READ 0
#define FILE_WRITE 1
struct String{
  std::string s;
  String(){} String(const char*c):s(c?c:""){} String(const std::string&x):s(x){}
  String(int v):s(std::to_string(v)){} String(unsigned v):s(std::to_string(v)){} String(long v):s(std::to_string(v)){} String(unsigned long v):s(std::to_string(v)){}
  String(long long v):s(std::to_string(v)){} String(unsigned long long v):s(std::to_string(v)){}
  String(float v,int d=2){char b[64];snprintf(b,sizeof b,"%.*f",d,v);s=b;} String(double v,int d=2){char b[64];snprintf(b,sizeof b,"%.*f",d,v);s=b;}
  size_t length()const{return s.size();} const char* c_str()const{return s.c_str();}
  char operator[](size_t i)const{return s[i];} char& operator[](size_t i){return s[i];}
  String& operator+=(const String&o){s+=o.s;return *this;} String& operator+=(const char*c){s+=c;return *this;} String& operator+=(char c){s+=c;return *this;}
  template<class T> typename std::enable_if<std::is_arithmetic<T>::value,String&>::type operator+=(T v){s+=String(v).s;return *this;}
  bool startsWith(const char*p)const{return s.rfind(p,0)==0;} bool endsWith(const char*p)const{size_t n=strlen(p);return s.size()>=n&&s.compare(s.size()-n,n,p)==0;}
  void remove(unsigned i,unsigned c=1){s.erase(i,c);} String substring(unsigned a,unsigned b)const{return String(s.substr(a,b-a));}
  int toInt()const{return atoi(s.c_str());} float toFloat()const{return float(atof(s.c_str()));}
  bool operator==(const char*c)const{return s==c;} bool operator!=(const char*c)const{return s!=c;} bool operator!=(const String&o)const{return s!=o.s;} bool operator==(const String&o)const{return s==o.s;}
};
inline String operator+(String a,const String&b){a+=b;return a;} inline String operator+(String a,const char*b){a+=b;return a;} inline String operator+(const char*a,const String&b){return String(a)+b;}
template<class T> inline typename std::enable_if<std::is_arithmetic<T>::value,String>::type operator+(String a,T v){a+=v;return a;}
struct IPAddress{uint32_t v=0;bool operator!=(const IPAddress&o)const{return v!=o.v;}bool operator==(const IPAddress&o)const{return v==o.v;}};
extern std::string g_serial;
struct SerialClass{void begin(int){} void println(){g_serial+="\n";} void println(const char*c){g_serial+=c;g_serial+="\n";} void println(const String&c){g_serial+=c.s;g_serial+="\n";} void println(const IPAddress&){g_serial+="ip\n";}
  void print(const char*c){g_serial+=c;} void print(const String&c){g_serial+=c.s;} void print(const IPAddress&){g_serial+="ip";}
  void write(const uint8_t*,size_t){} int available(){return 0;} int read(){return -1;}
  __attribute__((format(printf,2,3))) void printf(const char*f,...){char b[1024];va_list ap;va_start(ap,f);vsnprintf(b,sizeof b,f,ap);va_end(ap);g_serial+=b;} };
extern SerialClass Serial;
uint32_t millis(); void delay(uint32_t); void delayMicroseconds(uint32_t);
#include <memory>
#include <vector>
#include <map>
typedef std::map<std::string,std::shared_ptr<std::vector<uint8_t>>> MemFs;
extern MemFs g_fs;
struct File{
  std::shared_ptr<std::vector<uint8_t>> d; size_t pos=0; bool valid=false,dir=false; std::string nm; std::vector<std::string> list; size_t idx=0;
  explicit operator bool()const{return valid;} bool isDirectory()const{return dir;} const char* name()const{return nm.c_str();}
  size_t size()const{return d?d->size():0;}
  File openNextFile(){File f;if(!dir||idx>=list.size())return f;const std::string& k=list[idx++];f.d=g_fs.at(k);f.valid=true;f.nm=k.substr(1);return f;}
  bool seek(size_t p){pos=p;return true;}
  size_t read(uint8_t*b,size_t n){if(!d)return 0;size_t k=pos<d->size()?(d->size()-pos<n?d->size()-pos:n):0;memcpy(b,d->data()+pos,k);pos+=k;return k;}
  size_t write(const uint8_t*b,size_t n){if(!d)return 0;d->insert(d->end(),b,b+n);return n;}
  int getWriteError(){return 0;} void flush(){} void close(){valid=false;} };
struct LittleFSClass{ bool begin(bool=false){return true;} void end(){} bool format(){g_fs.clear();return true;} size_t totalBytes(){return 13u*1024u*1024u;}
  size_t usedBytes(){size_t u=0;for(auto&kv:g_fs)u+=kv.second->size();return u;}
  bool exists(const char*p){return g_fs.count(p)>0;} bool exists(const String&p){return exists(p.c_str());}
  File open(const char*p,int m=0){File f;if(!strcmp(p,"/")){f.valid=true;f.dir=true;for(auto&kv:g_fs)f.list.push_back(kv.first);return f;}
    if(m==FILE_WRITE){f.d=std::make_shared<std::vector<uint8_t>>();g_fs[p]=f.d;f.valid=true;f.nm=p;}
    else{auto it=g_fs.find(p);if(it!=g_fs.end()){f.d=it->second;f.valid=true;f.nm=p;}}
    return f;}
  File open(const String&p,int m=0){return open(p.c_str(),m);}
  bool rename(const char*a,const char*b){auto it=g_fs.find(a);if(it==g_fs.end())return false;g_fs[b]=it->second;g_fs.erase(a);return true;}
  bool remove(const char*p){return g_fs.erase(p)>0;} bool remove(const String&p){return remove(p.c_str());} };
extern LittleFSClass LittleFS;
extern std::map<std::string,std::vector<uint8_t>> g_nvs;
struct Preferences{ void end(){} bool isKey(const char*k){return g_nvs.count(k)>0;} bool begin(const char*,bool=false){return true;}
  size_t getBytesLength(const char*k){auto i=g_nvs.find(k);return i==g_nvs.end()?0:i->second.size();}
  size_t getBytes(const char*k,void*b,size_t n){auto i=g_nvs.find(k);if(i==g_nvs.end()||i->second.size()!=n)return 0;memcpy(b,i->second.data(),n);return n;}
  size_t putBytes(const char*k,const void*b,size_t n){g_nvs[k].assign((const uint8_t*)b,(const uint8_t*)b+n);return n;}
  template<class T> T getT(const char*k,T d){auto i=g_nvs.find(k);if(i==g_nvs.end()||i->second.size()!=sizeof(T))return d;T v;memcpy(&v,i->second.data(),sizeof v);return v;}
  template<class T> size_t putT(const char*k,T v){putBytes(k,&v,sizeof v);return sizeof v;}
  uint32_t getUInt(const char*k,uint32_t d=0){return getT<uint32_t>(k,d);} size_t putUInt(const char*k,uint32_t v){return putT(k,v);}
  float getFloat(const char*k,float d=0){return getT<float>(k,d);} size_t putFloat(const char*k,float v){return putT(k,v);}
  bool getBool(const char*k,bool d=false){return getT<bool>(k,d);} size_t putBool(const char*k,bool v){return putT(k,v);} };
enum HTTPMethod{HTTP_GET,HTTP_POST};
struct WebClient{IPAddress localIP(){return IPAddress();}};
extern std::map<std::string,std::function<void()>> g_routes; extern std::map<std::string,std::string> g_args,g_headers; extern int g_code; extern std::string g_body;
struct WebServer{ explicit WebServer(int){} void on(const char*p,HTTPMethod m,std::function<void()> f){g_routes[std::string(m==HTTP_GET?"GET ":"POST ")+p]=f;} void onNotFound(std::function<void()>){} void begin(){} void handleClient(){}
  void send(int c,const char*,const String&b){g_code=c;g_body=b.s;} void send(int c,const char*,const char*b){g_code=c;g_body=b;} void send_P(int c,const char*,const char*b){g_code=c;g_body=b;} void sendHeader(const char*,const char*){}
  String arg(const char*k){auto i=g_args.find(k);return i==g_args.end()?String():String(i->second.c_str());} bool hasArg(const char*k){return g_args.count(k)>0;}
  String header(const char*k){auto i=g_headers.find(k);return i==g_headers.end()?String():String(i->second.c_str());} void collectHeaders(const char**,size_t){} WebClient client(){return WebClient();} size_t streamFile(File&,const char*){return 0;} };
enum {WIFI_AP,WIFI_AP_STA}; enum {WL_CONNECTED=3};
struct WiFiClass{ bool mode(int){return true;} bool softAP(const char*,const char* =nullptr){return true;} IPAddress softAPIP(){return IPAddress();} void persistent(bool){} void begin(const char*,const char*){} int status(){return 0;} void setAutoReconnect(bool){} bool disconnect(bool=false,bool=false){return true;} };
extern WiFiClass WiFi;
typedef enum{ESP_RST_UNKNOWN,ESP_RST_POWERON,ESP_RST_EXT,ESP_RST_SW,ESP_RST_PANIC,ESP_RST_INT_WDT,ESP_RST_TASK_WDT,ESP_RST_WDT,ESP_RST_DEEPSLEEP,ESP_RST_BROWNOUT}esp_reset_reason_t;
esp_reset_reason_t esp_reset_reason(); uint32_t esp_random();
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
#define MALLOC_CAP_INTERNAL 4
void* heap_caps_realloc(void*,size_t,uint32_t); void* heap_caps_malloc(size_t,uint32_t); void heap_caps_free(void*); size_t heap_caps_get_largest_free_block(uint32_t); size_t heap_caps_get_total_size(uint32_t); bool heap_caps_check_integrity_all(bool); size_t heap_caps_get_free_size(uint32_t); size_t heap_caps_get_minimum_free_size(uint32_t);
int64_t esp_timer_get_time();
void esp_sntp_stop(); void sntp_set_time_sync_notification_cb(void(*)(struct timeval*)); void configTime(long,int,const char*,const char*);
typedef void* TaskHandle_t; constexpr int pdPASS=1;
int xTaskCreatePinnedToCore(void(*)(void*),const char*,uint32_t,void*,int,TaskHandle_t*,int); void vTaskDelay(int); void vTaskDelete(TaskHandle_t);
// ADC (μορφή ESP-IDF 5.x, όπως στο mocks.h)
typedef int esp_err_t; constexpr esp_err_t ESP_OK=0, ESP_ERR_TIMEOUT=0x107;
enum adc_channel_t{ADC_CHANNEL_0,ADC_CHANNEL_1,ADC_CHANNEL_2};
enum adc_atten_t{ADC_ATTEN_DB_0,ADC_ATTEN_DB_2_5,ADC_ATTEN_DB_6,ADC_ATTEN_DB_12};
enum adc_unit_t{ADC_UNIT_1,ADC_UNIT_2};
enum adc_bitwidth_t{ADC_BITWIDTH_DEFAULT=0,ADC_BITWIDTH_12=12};
enum adc_digi_convert_mode_t{ADC_CONV_SINGLE_UNIT_1};
enum adc_digi_output_format_t{ADC_DIGI_OUTPUT_FORMAT_TYPE2};
typedef struct{union{struct{uint32_t data:12;uint32_t reserved12:1;uint32_t channel:4;uint32_t unit:1;uint32_t reserved17_31:14;}type2;uint32_t val;};}adc_digi_output_data_t;
typedef struct adc_cont_t* adc_continuous_handle_t; typedef struct adc_cali_t* adc_cali_handle_t;
typedef struct{uint32_t size;uint8_t*buf;}adc_continuous_evt_data_t;
typedef bool(*adc_continuous_callback_t)(adc_continuous_handle_t,const adc_continuous_evt_data_t*,void*);
typedef struct{adc_continuous_callback_t on_conv_done,on_pool_ovf;}adc_continuous_evt_cbs_t;
typedef struct{uint32_t max_store_buf_size,conv_frame_size;}adc_continuous_handle_cfg_t;
typedef struct{uint8_t atten,channel,unit,bit_width;}adc_digi_pattern_config_t;
typedef struct{uint32_t pattern_num;adc_digi_pattern_config_t*adc_pattern;uint32_t sample_freq_hz;adc_digi_convert_mode_t conv_mode;adc_digi_output_format_t format;}adc_continuous_config_t;
typedef struct{adc_unit_t unit_id;adc_atten_t atten;adc_bitwidth_t bitwidth;int chan;}adc_cali_curve_fitting_config_t;
esp_err_t adc_continuous_new_handle(const adc_continuous_handle_cfg_t*,adc_continuous_handle_t*);
esp_err_t adc_continuous_config(adc_continuous_handle_t,const adc_continuous_config_t*);
esp_err_t adc_continuous_register_event_callbacks(adc_continuous_handle_t,const adc_continuous_evt_cbs_t*,void*);
esp_err_t adc_continuous_start(adc_continuous_handle_t); esp_err_t adc_continuous_stop(adc_continuous_handle_t); esp_err_t adc_continuous_deinit(adc_continuous_handle_t);
esp_err_t adc_continuous_read(adc_continuous_handle_t,uint8_t*,uint32_t,uint32_t*,uint32_t);
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t*,adc_cali_handle_t*);
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t,int,int*); esp_err_t adc_cali_delete_scheme_curve_fitting(adc_cali_handle_t);
