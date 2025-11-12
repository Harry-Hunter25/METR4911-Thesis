// ===== HT-HC32 — ultra-gentle 5-min sampler/uploader + RSSI (low TX + throttled TLS keep-alive) =====

struct SampleRec;

#include <Arduino.h>
#include <stdint.h>
#include <stdarg.h>
#include <Wire.h>
#include <ScioSense_ENS160.h>
#include <Adafruit_BME280.h>
#include <time.h>
#include <HaLow.h>

#if __has_include(<HalowClientSecure.h>)
  #include <HalowClientSecure.h>
  #define HALOW_SSL_CLIENT HalowClientSecure
#elif __has_include(<WiFiClientSecure.h>)
  #include <WiFiClientSecure.h>
  #define HALOW_SSL_CLIENT WiFiClientSecure
#else
  #error "Need HalowClientSecure or WiFiClientSecure"
#endif

extern "C" {
  #if __has_include("esp_halow.h")
    #include "esp_halow.h"
  #endif
  #if __has_include("esp_wifi.h")
    #include "esp_wifi.h"
  #endif
  #if __has_include("esp_system.h")
    #include "esp_system.h"
  #endif
}

#define DEBUG 1
static inline void dbg(const char* s){ if(DEBUG) Serial.println(s); }
static inline void dbgF(const char* fmt, ...){
  if(!DEBUG) return;
  char buf[256]; va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  Serial.println(buf);
}

// ---- Net / Elastic ----
const char* HALOW_SSID = "HT-baseone";
const char* HALOW_PASS = "heltec.org";
const char* ELASTIC_HOST        = "my-elasticsearch-project-cd8955.es.us-central1.gcp.elastic.cloud";
const int   ELASTIC_PORT        = 443;
const char* ELASTIC_INDEX       = "env-sensors";
const char* ELASTIC_API_KEY_B64 = "a2k1YVc1a0JCVjJ5LS1tODllSlE6U1I1RWM2Q1AyMm1mX3kzazltOXRGUQ==";
const char* NTP_SERVER          = "pool.ntp.org";

// ---- Pins / I2C ----
#define SDA_PIN     15
#define SCL_PIN     14
#define ADC_BAT_PIN 10
#define ADC_DC_PIN  11
#define CHG_PIN     16
#define DONE_PIN    17
#define I2C_FREQ    100000UL

// ---- ADC + cal ----
const float DIV_BAT = 1.37f;
const float DIV_DC  = 4.00f;
const int   ADC_RES_BITS = 12;

// ---- Timing (CHANGED: 5 min sample + 5 min upload) ----
const uint32_t SAMPLE_PERIOD_MS = 5UL * 60UL * 1000UL;   // 5 minutes
const uint32_t SEND_PERIOD_MS   = 5UL * 60UL * 1000UL;   // 5 minutes

// ---- Power / Join / TX config ----
const uint32_t PRE_JOIN_DELAY_MS   = 8000;
const uint32_t CONNECT_TIMEOUT_MS  = 30000;
// TX power step (quarter dBm units). 16 ≈ 4 dBm. Bump to 20 (~5 dBm) or 24 (~6 dBm) if needed.
const int8_t   WIFI_TX_POWER_UNITS = 16;

float VBAT_MIN_SEND = 0.0f;   // disabled (no guard)

// ---- Types / queue ----
struct SampleRec {
  uint32_t unix_ts;
  float tC, rh, p_hpa;
  float aqi, tvoc_ppb, eco2_ppm;
  float vbat, vdc;
  int16_t rssi_dbm;           // NEW: signal strength
};
struct Ring {
  static const size_t CAP=8;
  SampleRec buf[CAP]; size_t h=0,t=0,n=0;
  void push(const SampleRec& s){ if(n>=CAP){ h=(h+1)%CAP; n--; } buf[t]=s; t=(t+1)%CAP; n++; }
  bool pop(SampleRec& out){ if(!n) return false; out=buf[h]; h=(h+1)%CAP; n--; return true; }
  bool peek(SampleRec& out)const{ if(!n) return false; out=buf[h]; return true; }
  void clear(){ h=t=n=0; }
  size_t size()const{ return n; }
} q;

// ---- Sensors ----
ScioSense_ENS160 ens160(ENS160_I2CADDR_1);
Adafruit_BME280 bme;
bool ens_ok=false, bme_ok=false;
uint32_t ens_boot_ms=0;

// ---- Last values ----
float last_vbat=0, last_vdc=0;
float last_aqi=NAN, last_tvoc=NAN, last_eco2=NAN;

// ---- Persistent TLS client ----
HALOW_SSL_CLIENT gClient;
bool tls_up = false;

// ===== Helpers =====
static String iso8601_from_unix(uint32_t tsec){
  time_t t=(time_t)tsec; struct tm tm_local; localtime_r(&t,&tm_local);
  char buf[40]; strftime(buf,sizeof(buf),"%Y-%m-%dT%H:%M:%S+10:00",&tm_local);
  return String(buf);
}
static const char* wlStatusName(int st){
  switch(st){
    case WL_NO_SHIELD: return "NO_SHIELD"; case WL_IDLE_STATUS: return "IDLE";
    case WL_NO_SSID_AVAIL: return "NO_SSID"; case WL_SCAN_COMPLETED: return "SCAN_DONE";
    case WL_CONNECTED: return "CONNECTED"; case WL_CONNECT_FAILED: return "CONNECT_FAILED";
    case WL_CONNECTION_LOST: return "CONNECTION_LOST"; case WL_DISCONNECTED: return "DISCONNECTED";
    default: return "UNKNOWN";
  }
}
static void wifi_low_tx_ps(){
  #if __has_include("esp_wifi.h")
    esp_wifi_set_max_tx_power(WIFI_TX_POWER_UNITS);
    esp_wifi_set_ps(WIFI_PS_MAX_MODEM);
    dbgF("[RF] TX≈%.1f dBm, PS=MAX_MODEM", WIFI_TX_POWER_UNITS/4.0f);
  #endif
}
static bool ensure_halow_connected(){
  if(HaLow.status()==WL_CONNECTED) return true;
  delay(PRE_JOIN_DELAY_MS);
  #if __has_include("esp_halow.h")
    esp_halow_stop(); esp_halow_start();
  #elif __has_include("esp_wifi.h")
    esp_wifi_stop();  esp_wifi_start();
  #endif
  wifi_low_tx_ps();
  HaLow.init("AU");
  dbgF("[HALOW] joining SSID='%s'…", HALOW_SSID);
  HaLow.begin(HALOW_SSID, HALOW_PASS);

  uint32_t t0=millis(); int last=-999;
  while(millis()-t0 < CONNECT_TIMEOUT_MS){
    int st=HaLow.status();
    if(st!=last){ last=st; dbgF("[HALOW] %s (%d)", wlStatusName(st), st); }
    if(st==WL_CONNECTED){ dbg("[HALOW] CONNECTED"); return true; }
    delay(200);
  }
  dbg("[HALOW] join timeout");
  return false;
}
static bool ensure_tls_connected(){
  // With 5-min gaps, servers may close idle sockets; this reconnects if needed.
  if(tls_up && gClient.connected()) return true;
  if(!ensure_halow_connected()) return false;
  gClient.stop();
  gClient.setInsecure();
  dbg("[TLS] connect …");
  if(!gClient.connect(ELASTIC_HOST, ELASTIC_PORT)){ dbg("[TLS] connect() failed"); tls_up=false; return false; }
  tls_up=true;
  dbg("[TLS] connected (keep-alive)");
  return true;
}

// Throttled writer: send in small chunks with tiny gaps to reduce instantaneous RF current
static void write_throttled(HALOW_SSL_CLIENT& c, const String& s, size_t chunk=96, uint16_t gap_ms=5){
  const size_t N = s.length();
  for(size_t i=0;i<N;i+=chunk){
    size_t len = (i+chunk<=N) ? chunk : (N-i);
    c.write((const uint8_t*)s.c_str()+i, len);
    delay(gap_ms);
  }
}

static int16_t get_rssi_dbm(){
  if(HaLow.status()==WL_CONNECTED){
    // HaLow.RSSI() returns dBm on the Heltec core
    int r = HaLow.RSSI();
    return (int16_t)r;
  }
  return (int16_t)-32768; // sentinel for "not available"
}

// Sensors
static void try_init_ENS160(){
  Serial.print("ENS160 @0x53… ");
  if(!ens160.begin()){ Serial.print("fail, 0x52… "); ens160 = ScioSense_ENS160(ENS160_I2CADDR_0); ens_ok = ens160.begin(); }
  else ens_ok=true;
  if(ens_ok){
    #if defined(ENS160_OPMODE_STD)
      ens160.setMode(ENS160_OPMODE_STD);
    #else
      ens160.setMode(ENS160_MODE_STD);
    #endif
    Serial.println("OK");
  } else Serial.println("NOT FOUND");
}
static void try_init_BME280(){
  Serial.print("BME280 @0x76… ");
  bme_ok=bme.begin(0x76);
  if(!bme_ok){ Serial.print("fail, 0x77… "); bme_ok=bme.begin(0x77); }
  if(bme_ok){
    bme.setSampling(Adafruit_BME280::MODE_FORCED,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::FILTER_X2);
    Serial.println("OK");
  } else Serial.println("NOT FOUND");
}
static void sensors_sleep(){
  if(ens_ok){
    #if defined(ENS160_OPMODE_DEEP_SLEEP)
      if(!ens160.setMode(ENS160_OPMODE_DEEP_SLEEP)) ens160.setMode(ENS160_OPMODE_IDLE);
    #elif defined(ENS160_MODE_DEEP)
      if(!ens160.setMode(ENS160_MODE_DEEP)) ens160.setMode(ENS160_MODE_IDLE);
    #endif
  }
  if(bme_ok) bme.setSampling(Adafruit_BME280::MODE_SLEEP);
  Wire.end();
}
static void sensors_wake(){
  Wire.begin(SDA_PIN,SCL_PIN,I2C_FREQ);
  if(ens_ok){
    #if defined(ENS160_OPMODE_STD)
      ens160.setMode(ENS160_OPMODE_STD);
    #else
      ens160.setMode(ENS160_MODE_STD);
    #endif
    delay(40);
  }
  if(bme_ok){
    bme.setSampling(Adafruit_BME280::MODE_FORCED,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::FILTER_X2);
  }
}

// ADC
static float readBatVoltage(){
  long sum=0; const int N=8;
  for(int i=0;i<N;++i){ sum+=analogReadMilliVolts(ADC_BAT_PIN); delay(2); }
  float v=((sum/(float)N)/1000.0f)*DIV_BAT;
  if(v<2.7f) v=2.7f; if(v>4.35f) v=4.35f;
  return v;
}
static float readDcVoltage(){
  pinMode(ADC_DC_PIN, INPUT_PULLDOWN); delay(5);
  long mv=analogReadMilliVolts(ADC_DC_PIN);
  float v=(mv/1000.0f)*DIV_DC;
  if(v<1.5f) v=0.0f;
  return v;
}

// Minimal JSON body (+ RSSI)
static String build_json_min(const SampleRec& s){
  String j; j.reserve(256);
  j += "{";
    j += "\"@timestamp\":\""; j += iso8601_from_unix(s.unix_ts); j += "\",";
    j += "\"temp_C\":";       j += (isnan(s.tC)? "null" : String(s.tC,2)); j += ",";
    j += "\"rh_pct\":";       j += (isnan(s.rh)? "null" : String(s.rh,2)); j += ",";
    j += "\"pressure_hPa\":"; j += (isnan(s.p_hpa)? "null" : String(s.p_hpa,2)); j += ",";
    j += "\"aqi\":";          j += (isnan(s.aqi)? "null" : String(s.aqi,0)); j += ",";
    j += "\"tvoc_ppb\":";     j += (isnan(s.tvoc_ppb)? "null" : String(s.tvoc_ppb,0)); j += ",";
    j += "\"eco2_ppm\":";     j += (isnan(s.eco2_ppm)? "null" : String(s.eco2_ppm,0)); j += ",";
    j += "\"batt_V\":";       j += (isnan(s.vbat)? "null" : String(s.vbat,3)); j += ",";
    j += "\"dc_in_V\":";      j += (isnan(s.vdc)? "null" : String(s.vdc,3)); j += ",";
    j += "\"rssi_dbm\":";     j += (s.rssi_dbm <= -300 ? String("null") : String(s.rssi_dbm));
  j += "}";
  return j;
}

// Single-doc POST using persistent keep-alive, with throttled writes
static bool post_one_keepalive(const SampleRec& s){
  if(VBAT_MIN_SEND>0.0f && last_vbat>0 && last_vbat<VBAT_MIN_SEND){ return false; }
  if(!ensure_tls_connected()) return false;

  String body = build_json_min(s);
  String req;
  req  = String("POST /") + ELASTIC_INDEX + "/_doc HTTP/1.1\r\n";
  req += "Host: " + String(ELASTIC_HOST) + "\r\n";
  req += "Authorization: ApiKey " + String(ELASTIC_API_KEY_B64) + "\r\n";
  req += "Content-Type: application/json\r\n";
  req += "Connection: keep-alive\r\n";
  req += "Content-Length: " + String(body.length()) + "\r\n\r\n";

  sensors_sleep();

  write_throttled(gClient, req, 96, 5);
  write_throttled(gClient, body, 96, 5);

  uint32_t t0=millis();
  while(!gClient.available() && millis()-t0<6000) { delay(5); }
  bool ok=false;
  if(gClient.available()){
    String status = gClient.readStringUntil('\n');
    if(status.indexOf(" 200 ")>=0 || status.indexOf(" 201 ")>=0) ok=true;
    for(int i=0;i<20 && gClient.connected(); ++i){
      String line=gClient.readStringUntil('\n'); if(line=="\r") break;
    }
  }
  sensors_wake();
  wifi_low_tx_ps();

  if(!gClient.connected()){ tls_up=false; }
  return ok;
}

// ===== Setup / Loop =====
void setup(){
  Serial.begin(115200); delay(250);
  Serial.println("HT-HC32 — ultra-gentle 5-min uploader (+RSSI, low TX, throttled TLS)");
  #if __has_include("esp_system.h")
    dbgF("Reset reason: %d", (int)esp_reset_reason());
  #endif

  #ifdef CONFIG_IDF_TARGET_ESP32S3
    setCpuFrequencyMhz(80);
    dbg("[CPU] 80 MHz");
  #endif

  Wire.begin(SDA_PIN,SCL_PIN,I2C_FREQ);
  try_init_ENS160(); try_init_BME280();

  analogReadResolution(ADC_RES_BITS);
  analogSetPinAttenuation(ADC_BAT_PIN,ADC_11db);
  analogSetPinAttenuation(ADC_DC_PIN,ADC_11db);

  pinMode(CHG_PIN,INPUT_PULLUP);
  pinMode(DONE_PIN,INPUT_PULLUP);

  // One-time NTP (best-effort)
  if(ensure_halow_connected()){
    configTime(10*3600,0,NTP_SERVER);
    for(int i=0;i<30 && time(nullptr)<1700000000; ++i) delay(200);
  }
  wifi_low_tx_ps();
  ens_boot_ms = millis();
}

void loop(){
  static uint32_t next_sample=0, next_send=0;
  uint32_t now = millis();

  // Sample every 5 min
  if((int32_t)(now - next_sample) >= 0){
    next_sample = now + SAMPLE_PERIOD_MS;

    SampleRec s{}; s.unix_ts = (uint32_t)time(nullptr);

    // BME280 (low oversampling)
    if(bme_ok){
      bme.takeForcedMeasurement();
      s.tC = bme.readTemperature();
      s.rh = bme.readHumidity();
      s.p_hpa = bme.readPressure()/100.0f;
    } else { s.tC=NAN; s.rh=NAN; s.p_hpa=NAN; }

    // ENS160 (short retry)
    if(ens_ok){
      float aqi,tvoc,eco2; bool ok=false;
      for(int i=0;i<3 && !ok; ++i){
        ens160.measure(true); delay(100);
        int a=ens160.getAQI(); uint16_t tv=ens160.getTVOC(); uint16_t co2=ens160.geteCO2();
        bool sane = ((a>=1 && a<=5) || tv>0 || co2>=400);
        if(sane){ s.aqi=a; s.tvoc_ppb=tv; s.eco2_ppm=co2; ok=true; }
      }
      if(!isnan(last_aqi) && isnan(s.aqi)) s.aqi=last_aqi;
      if(!isnan(last_tvoc) && isnan(s.tvoc_ppb)) s.tvoc_ppb=last_tvoc;
      if(!isnan(last_eco2) && isnan(s.eco2_ppm)) s.eco2_ppm=last_eco2;
      if(!isnan(s.aqi)) last_aqi=s.aqi;
      if(!isnan(s.tvoc_ppb)) last_tvoc=s.tvoc_ppb;
      if(!isnan(s.eco2_ppm)) last_eco2=s.eco2_ppm;
    } else { s.aqi=NAN; s.tvoc_ppb=NAN; s.eco2_ppm=NAN; }

    // ADC
    last_vbat = s.vbat = readBatVoltage();
    last_vdc  = s.vdc  = readDcVoltage();

    // RSSI
    s.rssi_dbm = get_rssi_dbm();

    q.push(s);
    dbgF("[SAMPLE] q=%u @ %s  VBAT=%.3fV DC=%.3fV RSSI=%d dBm",
         (unsigned)q.size(), iso8601_from_unix(s.unix_ts).c_str(), s.vbat, s.vdc, (int)s.rssi_dbm);
  }

  // Send every 5 min (one doc, persistent TLS, throttled)
  if((int32_t)(now - next_send) >= 0){
    next_send = now + SEND_PERIOD_MS;

    SampleRec s{};
    if(q.peek(s)){
      bool ok = post_one_keepalive(s);
      if(ok){ q.pop(s); dbg("[SEND] OK"); }
      else  { dbg("[SEND] FAIL (kept)"); }
    } else {
      dbg("[SEND] nothing queued");
    }
  }
}
