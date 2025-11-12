// ===================== Wi-Fi HaLow (ESP HALOW) version =====================
#include <HaLow.h>
#include <HalowClientSecure.h>
#include <Wire.h>
#include "time.h"

// (Optional) low-level headers if present on your core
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

// ========= YOUR CREDS / DEST =========
const char* HALOW_SSID = "Ourwater2-4";
const char* HALOW_PASS = "Rain@2015";

const char* ELASTIC_HOST = "wifihalow-c4bd61.es.asia-south1.gcp.elastic.cloud";
const int   ELASTIC_PORT = 443;
const char* ELASTIC_API_KEY = "bmFxQU5wa0JiYUxmcTkxYTF4ZWc6Z3RGdU91LW05UUwxU3lweHdnaFJvdw==";
const char* INDEX_NAME = "env-sensors"; // change if you like

// ========= NTP (UTC) =========
const char* NTP_SERVER = "pool.ntp.org";
const long  GMT_OFFSET_SEC = 0;
const int   DST_OFFSET_SEC = 0;

// ========= I2C PINS =========
#define SDA_PIN 21
#define SCL_PIN 22

// ========= ENS160 (Adafruit fork) =========
#include "ScioSense_ENS160.h"
ScioSense_ENS160 ens160(ENS160_I2CADDR_1); // 0x53 (fallback 0x52)

// ========= BME280 =========
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
Adafruit_BME280 bme; // I2C @ 0x77

// ========= GP2Y1010AU0F DUST =========
// V-LED -> 5V via 150Ω; LED-GND -> GND; LED -> DUST_LED_PIN
// Vo -> DUST_ADC_PIN; S-GND -> GND; Vcc -> 5V; (220µF across V-LED↔LED-GND optional)
#define DUST_LED_PIN 4
#define DUST_ADC_PIN 34 // ADC1

// ========= Smoothing helpers (SMA size = 6) =========
template<typename T, int N>
struct SMA {
  T buf[N]; int idx = 0; int filled = 0;
  void add(T v){ buf[idx]=v; idx=(idx+1)%N; if(filled<N) filled++; }
  T avg() const { if(!filled) return 0; double s=0; for(int i=0;i<filled;i++) s+=buf[i]; return (T)(s/filled); }
  void reset(){ idx=0; filled=0; }
};
SMA<float, 6>   avgT, avgRH, avgP, avgDust;
SMA<uint16_t,6> avgTVOC, avgECO2;
SMA<uint8_t, 6> avgAQI;

// ========= Timing (6 samples/min; 1 send/min) =========
unsigned long lastSampleMs = 0;
unsigned long lastSendMs   = 0;
const unsigned long SAMPLE_PERIOD_MS = 10'000;  // 10 s
const unsigned long SEND_PERIOD_MS   = 60'000;  // 60 s
int samplesThisWindow = 0;

// ========= Networking =========
HalowClientSecure client;

String deviceMAC() {
  uint8_t mac[6]; HaLow.macAddress(mac);
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

void connectHaLow() {
  Serial.printf("HaLow: connecting to %s ...\n", HALOW_SSID);
  HaLow.mode(HALOW_MODE_STA);
  HaLow.begin(HALOW_SSID, HALOW_PASS);
  unsigned long start = millis();
  while (HaLow.status() != WL_CONNECTED) {
    delay(300); Serial.print(".");
    if (millis() - start > 20000) {
      Serial.println("\nHaLow retry...");
      HaLow.disconnect(); HaLow.begin(HALOW_SSID, HALOW_PASS); start = millis();
    }
  }
  Serial.println("\nHaLow connected. IP: " + HaLow.localIP().toString());
}

void setupTimeUTC() {
  configTime(GMT_OFFSET_SEC, DST_OFFSET_SEC, NTP_SERVER);
  Serial.print("Waiting for NTP time");
  struct tm tmUTC;
  for (int i=0; i<40; ++i) {
    if (getLocalTime(&tmUTC, 500)) { Serial.println(" ✓"); return; }
    Serial.print(".");
  }
  Serial.println("\nWARN: NTP time not set (will send without @timestamp until available).");
}

String getTimeISO8601_UTC() {
  struct tm tmUTC;
  if (!getLocalTime(&tmUTC)) return "";
  char buf[25];
  strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tmUTC);
  return String(buf);
}

// ======= Dust sensor read (pulsed method) =======
float readDustVoltage() {
  digitalWrite(DUST_LED_PIN, HIGH);
  delayMicroseconds(280);
  int adc = analogRead(DUST_ADC_PIN);
  delayMicroseconds(40);
  digitalWrite(DUST_LED_PIN, LOW);
  delayMicroseconds(9680);
  return (adc * (3.3f / 4095.0f)); // ADC ref ~3.3 V on HT-HC32 cores as well
}
float convertVoltageToDust_mg_m3(float v) {
  float mgm3 = 0.68f * v - 0.10f; // simple first-order fit
  if (mgm3 < 0) mgm3 = 0;
  return mgm3;
}

bool postToElastic(const String& body) {
  if (!client.connect(ELASTIC_HOST, ELASTIC_PORT)) {
    Serial.println("HTTPS connect failed");
    return false;
  }
  String path = String("/") + INDEX_NAME + "/_doc";
  String req;
  req.reserve(256 + body.length());
  req += "POST " + path + " HTTP/1.1\r\n";
  req += "Host: " + String(ELASTIC_HOST) + "\r\n";
  req += "Authorization: ApiKey " + String(ELASTIC_API_KEY) + "\r\n";
  req += "User-Agent: halow-env-sensor/1.3\r\n";
  req += "Content-Type: application/json\r\n";
  req += "Connection: close\r\n";
  req += "Content-Length: " + String(body.length()) + "\r\n\r\n";
  req += body;

  client.print(req);

  String status = client.readStringUntil('\n');
  status.trim();
  Serial.println("Elastic response: " + status);

  while (client.connected() || client.available()) client.read();
  client.stop();

  return (status.indexOf("200") > 0) || (status.indexOf("201") > 0);
}

void setup() {
  Serial.begin(115200); delay(200);
  Serial.println("\nESP-HaLow: 6 samples/min → averaged → Elastic every minute (with NTP @timestamp)");

  pinMode(DUST_LED_PIN, OUTPUT);
  digitalWrite(DUST_LED_PIN, LOW);

  connectHaLow();
  setupTimeUTC();

  client.setInsecure(); // TODO: pin Elastic CA for production

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  // BME280 @ 0x77
  Serial.print("Init BME280 @ 0x77 ... ");
  bool bmeOK = bme.begin(0x77, &Wire);
  if (!bmeOK) { Serial.println("FAILED"); while (1) delay(10); }
  Serial.println("OK");
  bme.setSampling(
    Adafruit_BME280::MODE_NORMAL,
    Adafruit_BME280::SAMPLING_X2,
    Adafruit_BME280::SAMPLING_X2,
    Adafruit_BME280::SAMPLING_X2,
    Adafruit_BME280::FILTER_X4,
    Adafruit_BME280::STANDBY_MS_250
  );

  // ENS160 @ 0x53 -> fallback 0x52
  Serial.print("Init ENS160 @ 0x53 ... ");
  if (!ens160.begin()) {
    Serial.println("not found, trying 0x52 ...");
    ens160 = ScioSense_ENS160(ENS160_I2CADDR_0);
    if (!ens160.begin()) { Serial.println("FAILED"); while (1) delay(10); }
  } else {
    Serial.println("OK");
  }
  if (!ens160.setMode(ENS160_OPMODE_STD)) {
    Serial.println("WARN: failed to set STANDARD mode.");
  }

  Serial.println("Minute-avg fields: temp_c, rh_pct, pressure_hpa, aqi, tvoc_ppb, eco2_ppm, dust_mg_m3");
}

void loop() {
  if (HaLow.status() != WL_CONNECTED) connectHaLow();

  unsigned long now = millis();

  // --- Take one sample every 10 s (6 per minute) ---
  if (now - lastSampleMs >= SAMPLE_PERIOD_MS) {
    lastSampleMs = now;

    // BME280
    float tC  = bme.readTemperature();
    float rh  = bme.readHumidity();
    float hPa = bme.readPressure() / 100.0f;

    // ENS160 (with compensation)
    ens160.set_envdata(tC, rh);
    uint8_t  aqi  = 0;
    uint16_t tvoc = 0;
    uint16_t eco2 = 0;
    if (ens160.available()) {
      ens160.measure(true);
      aqi  = ens160.getAQI();
      tvoc = ens160.getTVOC();
      eco2 = ens160.geteCO2();
    }

    // Dust
    float dustV   = readDustVoltage();
    float dust_mg = convertVoltageToDust_mg_m3(dustV);

    // Add to SMAs
    avgT.add(tC); avgRH.add(rh); avgP.add(hPa);
    avgAQI.add(aqi); avgTVOC.add(tvoc); avgECO2.add(eco2);
    avgDust.add(dust_mg);

    samplesThisWindow = min(samplesThisWindow + 1, 6);

    Serial.printf("[Sample %d/6] T=%.2f°C RH=%.2f%% P=%.2f hPa | AQI=%u TVOC=%u eCO2=%u | Dust=%.3f mg/m^3\n",
                  samplesThisWindow, tC, rh, hPa, aqi, tvoc, eco2, dust_mg);
  }

  // --- Send once per minute, using the averages of the current window ---
  if (now - lastSendMs >= SEND_PERIOD_MS && samplesThisWindow > 0) {
    lastSendMs = now;

    String iso = getTimeISO8601_UTC(); // may be "" if NTP not ready

    // Build JSON with averaged values
    String body;
    body.reserve(450);
    body += "{";
    body += "\"device_mac\":\"" + deviceMAC() + "\",";
    if (iso.length()) body += "\"@timestamp\":\"" + iso + "\",";
    body += "\"ts_ms\":" + String((uint64_t)millis()) + ",";
    body += "\"samples\":6,";
    body += "\"temp_c\":"        + String(avgT.avg(),   2) + ",";
    body += "\"rh_pct\":"        + String(avgRH.avg(),  2) + ",";
    body += "\"pressure_hpa\":"  + String(avgP.avg(),   2) + ",";
    body += "\"aqi\":"           + String(avgAQI.avg()) + ",";
    body += "\"tvoc_ppb\":"      + String(avgTVOC.avg()) + ",";
    body += "\"eco2_ppm\":"      + String(avgECO2.avg()) + ",";
    body += "\"dust_mg_m3\":"    + String(avgDust.avg(), 3) + ",";
    body += "\"window_secs\":60";
    body += "}";

    bool ok = postToElastic(body);
    if (!ok) Serial.println("POST failed (check key/index/endpoint).");
    
    // Reset window for the next minute
    avgT.reset(); avgRH.reset(); avgP.reset();
    avgAQI.reset(); avgTVOC.reset(); avgECO2.reset();
    avgDust.reset();
    samplesThisWindow = 0;

    Serial.println("Sent minute-average payload to Elastic.");
  }

  delay(50);
}
