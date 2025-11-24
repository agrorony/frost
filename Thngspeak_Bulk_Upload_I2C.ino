/******************************************************
 * ESP32 → ThingSpeak bulk uploader with hourly flush
 * - Reads a sensor every 10 minutes
 * - Stores entries in SPIFFS as:
 *     { "created_at": "...Z", "field": 1, "value": 20.5 }
 * - Each hour, builds ThingSpeak bulk JSON and uploads
 ******************************************************/

#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <FS.h>
#include <SPIFFS.h>
#include <time.h>
#include "esp_sntp.h"

// ========= USER CONFIG =========
const char* WIFI_SSID       = "HUJI-guest";
const char* WIFI_PASS       = "";

const unsigned long CHANNEL_ID = 2990939;               // <-- your channel
const char* WRITE_API_KEY      = "PDI2G12G2I2B4U51";  // <-- your key
const char* BULK_URL_BASE      = "https://api.thingspeak.com/channels/";

// File where we buffer updates
const char* BUFFER_PATH = "/updates.json";

// NTP / time zone (use UTC filenames; adjust offset if you want local)
static const char* NTP_SERVER = "pool.ntp.org";

// Pressure calibration constants for the specific sensor
const float P_MIN = -15.0;
const float P_MAX = 15.0;
const uint16_t OUTPUT_MIN = 1638;
const uint16_t OUTPUT_MAX = 14745;
const float PSI_to_mBar = 68.95;

//I2C parameters
const uint8_t SENSOR_ADDR = 0x68; 
const uint8_t MP_ADDR = 0x70; 

//Time Intervals0
const uint8_t time_interval = 10; //Time interval in minutes
const uint8_t upload_interval = 60; //Uploading interval in minutes

//Sensor and MCT Configuration
const uint8_t reps = 30;
const uint8_t no_sensors =8;
const uint8_t ESP_No = 3;

// Storage Variables
float pres_arr[reps][no_sensors][2];
float temp_arr[reps][8];
float pres_med[no_sensors][2];
float temp_med[8];
int time_s ; // variable for the second
uint16_t raw_pressure;
uint16_t raw_temp;
float min_v;
float mod;
String csv[2];
bool failed_upload=0;
uint8_t field[2];

RTC_DATA_ATTR time_t rtc_last_epoch = 0;
RTC_DATA_ATTR uint64_t secs_to_sleep;
RTC_DATA_ATTR uint64_t current_rec = 1;
RTC_DATA_ATTR uint64_t prev_rec = 0;

// ========= WIFI =========
bool ensureWiFi(uint32_t timeout_ms = 15000) {
  if (WiFi.status() == WL_CONNECTED) return true;
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < timeout_ms) {
    delay(250);
  }
  return WiFi.status() == WL_CONNECTED;
}


// ========= TIME (UTC) =========


bool waitForNtpSync(uint32_t timeoutMs = 10000) {
  uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    if (sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) {
      return true;
    }
    delay(200);
  }
  return false;
}

void syncTimeIfWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    configTime(0,0, NTP_SERVER, "time.nist.gov");
    //struct tm timeinfo;
    // Wait briefly for SNTP (avoid long waiting in ultra-low-power apps)
    while(!waitForNtpSync())
    {
    }
    delay(50);
    time_t now = time(nullptr);
    struct timeval tv = {now, 0 };
    settimeofday(&tv, nullptr);
  }
}

String iso8601_utc_now() {
  time_t now = time(nullptr);
  struct tm tm_utc;
  gmtime_r(&now, &tm_utc);
  char buf[25];
  strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
  return String(buf);
}

static void set_rtc_epoch(time_t epoch) 
{
  struct timeval tv = { epoch, 0 };
  settimeofday(&tv, nullptr);
}

// ========= FS HELPERS =========
bool initFS() {
  if (!SPIFFS.begin(true)) {  // format if mount fails
    Serial.println("SPIFFS mount failed");
    return false;
  }
  return true;
}

// Create file with {"updates":[]} if missing
bool ensureBufferInit() {
  if (SPIFFS.exists(BUFFER_PATH))
  {
    Serial.println("File Exists");
    return true;
  }
  Serial.println("File Being written");
  File f = SPIFFS.open(BUFFER_PATH, FILE_WRITE);
  if (!f)
  {
    Serial.println("File Fail");
    return false;
  }
  f.print("{\"updates\":[]}");
  f.flush();
  f.close();
  return true;
}

// Append one entry {created_at, field, value} to /buffer.json
bool appendEntryToBufferTS(const String& created_at,
                           uint8_t fields[],
                           String values[],
                           uint8_t count) {
  if (!ensureBufferInit()) return false;

  // 1) Load current JSON from SPIFFS
  File f = SPIFFS.open(BUFFER_PATH, FILE_READ);
  if (!f) return false;
  DynamicJsonDocument doc(1024 * 16);
  DeserializationError err = deserializeJson(doc, f);
  f.close();
  if (err) {
    Serial.printf("deserializeJson error: %s\n", err.c_str());
    return false;
  }
// 4) Now try to read it as an array (read-only cast)
  JsonArray updates = doc["updates"].as<JsonArray>();

  // 2) Ensure top-level array exists
  delay(50);
  // 3) Find existing object for this timestamp (or create one)
  JsonObject u = JsonObject(); // null
  for (JsonObject it : updates) {
    const char* ts = it["created_at"].as<const char*>();
    if (ts && created_at.equals(ts)) {
      u = it; // reuse
      break;
    }
  }
  if (u.isNull()) {
    u = updates.createNestedObject();
    u["created_at"] = created_at; // set timestamp once
  }

  // 4) Write/overwrite the requested fields (as strings, unchanged)
  for (uint8_t i = 0; i < count; ++i) {
    uint8_t fld = fields[i];
    const String& val = values[i];
    if (fld < 1 || fld > 8) {
      Serial.printf("appendEntryToBufferTS: skip invalid field %u\n", fld);
      continue;
    }
    if (val.length() == 0) {
      Serial.printf("appendEntryToBufferTS: skip empty value for field %u\n", fld);
      continue;
    }
    char key[8];
    snprintf(key, sizeof(key), "field%u", fld);
    u[key] = val;   // keep as String (no parsing)
  }
  // 5) Rewrite the file
  f = SPIFFS.open(BUFFER_PATH, FILE_WRITE);
  if (!f) return false;
  if (serializeJson(doc, f) == 0) {
    f.close();
    return false;
  }
  f.flush();
  f.close();
  return true;
}
// Count buffered entries
size_t countBufferedEntries() {
  if (!SPIFFS.exists(BUFFER_PATH)) return 0;
  File f = SPIFFS.open(BUFFER_PATH, FILE_READ);
  if (!f) return 0;
  DynamicJsonDocument doc(1024*16);
  if (deserializeJson(doc, f)) { f.close(); return 0; }
  f.close();
  JsonArray updates = doc["updates"].as<JsonArray>();
  return updates.size();
}

// Clear buffer after successful upload
void clearBuffer() {
  Serial.println("Deleting Files");
  { File f = SPIFFS.open(BUFFER_PATH, FILE_READ); if (f) f.close(); }
  SPIFFS.remove(BUFFER_PATH);
}

// ========= BULK UPLOAD =========
bool uploadBulkToThingSpeak() {
  if (!SPIFFS.exists(BUFFER_PATH)) {
    Serial.println("No buffer file.");
    return false;
  }

  // Load the on-disk JSON: { "updates": [ ... ] }
  File f = SPIFFS.open(BUFFER_PATH, FILE_READ);
  if (!f) {
    Serial.println("Open buffer failed");
    return false;
  }

  DynamicJsonDocument doc(1024 * 32);
  DeserializationError err = deserializeJson(doc, f);
  f.close();
  if (err) {
    Serial.printf("deserializeJson error: %s\n", err.c_str());
    return false;
  }

  JsonArray updates = doc["updates"].as<JsonArray>();
  if (updates.isNull() || updates.size() == 0) {
    Serial.println("No updates to upload (array empty).");
    return true; // nothing to do, but not an error
  }

  // Build final payload: {"write_api_key":"...", "updates":[...]}
  String payload;
  payload.reserve(measureJson(updates) + 64);  // headroom
  payload += "{\"write_api_key\":\"";
  payload += WRITE_API_KEY;
  payload += "\",\"updates\":";
  String s;
  serializeJson(updates, s);
  payload += s;
  payload +="}";


  // POST to ThingSpeak
  const String url = String(BULK_URL_BASE) + CHANNEL_ID + "/bulk_update.json";
  HTTPClient http;
  http.begin(url);
  http.addHeader("Content-Type", "application/json");
  Serial.println(payload);
  int code = http.POST(payload);
  String resp = http.getString();
  http.end();

  Serial.printf("Bulk POST → HTTP %d\n", code);
  if (resp.length()) Serial.println(resp);

  // Success: ThingSpeak bulk usually returns 202
  if (code == 202) {
    clearBuffer();   // wipe file only on success
    return true;
  }
  return false;
}


// ========= SAMPLING / SCHEDULING =========
void collectAndAppend(String ts) 
{
  Collect();
  for (int meas=0; meas<2; meas++)
    {
      csv[meas] = Parse_Array(meas,pres_med);
      field[meas]  = meas+(2*(ESP_No-1)+1);
    }
    bool ok = appendEntryToBufferTS(ts.c_str(), field, csv,2);
    Serial.printf("Append %s  field%u=%s  field%u=%s  -> %s\n",
                ts.c_str(),
                field[0], csv[0].c_str(),
                field[1], csv[1].c_str(),
                ok ? "OK" : "FAIL");
}

String Parse_Array(int meas,float pres_med[][2])
{
  String csv = "";
  for (int i=0; i < no_sensors; i++)
  {
    if (i > 0) csv += ",";  // don't add a comma before the first value
    csv += String(pres_med[i][meas], 3);
  }
  return csv;
}
void Collect ()
{
  for (uint8_t pos = 0; pos<reps;pos++)
  {
    for(uint8_t bus =0;bus<no_sensors;bus++)
    {
      Read_Vals(bus,pos);
      delay(100);
    }
    delay(100);
  }
  calculate_column_medians(pres_arr, pres_med);
}


void Read_Vals(uint8_t bus, uint8_t pos)
{
  Address_Mux(bus);
  Wire.beginTransmission(SENSOR_ADDR);
  if (Wire.endTransmission()==0)
  {
    delay(5);
    Wire.requestFrom(SENSOR_ADDR, (uint8_t)4);
    if (Wire.available() >= 4) {
      uint8_t msb_p = Wire.read();
      uint8_t lsb_p = Wire.read();
      uint8_t msb_t = Wire.read();
      uint8_t lsb_t = Wire.read();

      // Extract 14-bit pressure value
      raw_pressure = ((msb_p & 0x3F) << 8) | lsb_p;
      float pres = ((float)(raw_pressure - OUTPUT_MIN) * (P_MAX - P_MIN)*PSI_to_mBar / (OUTPUT_MAX - OUTPUT_MIN)) + P_MIN*PSI_to_mBar;
      pres_arr[pos][bus][0]= pres;
      // Extract 11-bit temperature value
      raw_temp = ((uint16_t)msb_t << 3) | (lsb_t >> 5);
      float temp = ((float)raw_temp * 200.0 / 2047.0) - 50.0;
      pres_arr[pos][bus][1] = temp;
    } else {
      Serial.println("Sensor read error.");
    }
  }
  else
  {
    pres_arr[pos][bus][0]= NAN;
    pres_arr[pos][bus][1] = NAN;
  }
}

void calculate_column_medians(float arr[][no_sensors][2], float median_arr[][2]) {
  for (int meas =0; meas <2; meas++)
  {
    for (int col = 0; col < no_sensors; col++) 
    {
      float temp[reps];

      // Copy the column values into a temporary array
      for (int row = 0; row < reps; row++)
       {
        temp[row] = arr[row][col][meas];
      }

      // Sort the temporary array
      std::sort(temp, temp + reps);

      // Calculate median
      if (reps % 2 == 0) {
        median_arr[col][meas] = (temp[4] + temp[5]) / 2.0;
      } else {
        median_arr[col][meas] = temp[10];  // Shouldn't happen here, 30 is even
      }
    }
  }
}


// ========= I2C Bus Scanning =========

void Address_Mux(uint8_t bus){
  Wire.beginTransmission(MP_ADDR);  // TCA9548A address
  Wire.write(1 << bus);          // send byte to select bus
  Wire.endTransmission();
}

void Scan_I2C_Add()
{
  byte error, address;
  int nDevices;
  Serial.println("Scanning...");
  nDevices = 0;
  for(address = 1; address < 127; address++ ) {
    Wire.beginTransmission(address);
    error = Wire.endTransmission();
    if (error == 0) {
      Serial.print("I2C device found at address 0x");
      if (address<16) {
        Serial.print("0");
      }
      Serial.println(address,HEX);
      nDevices++;
    }
    else if (error==4) {
      Serial.print("Unknown error at address 0x");
      if (address<16) {
        Serial.print("0");
      }
      Serial.println(address,HEX);
    }    
  }
  if (nDevices == 0) {
    Serial.println("No I2C devices found\n");
  }
  else {
    Serial.println("done\n");
  }
  delay(5000);          
}


// ========= Deep Sleep =========

void goToSleep() {
  time_t now = time(nullptr);
  struct tm timeinfo;
  gmtime_r(&now, &timeinfo);
  min_v = float(timeinfo.tm_min) + float(timeinfo.tm_sec)/60.0;
  mod = fmod(min_v,time_interval);
  secs_to_sleep = uint64_t(max(0.0,floor((time_interval-mod)*60.0)));
  Serial.println(secs_to_sleep);
  if (secs_to_sleep<50)
  {
    secs_to_sleep+=50;
  }
  esp_deep_sleep(secs_to_sleep * 1000000ULL);
}


// ========= Main Code==========

void setup() 
{
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(10000); 
  delay(300);
  initFS();
  Serial.println(current_rec);
  if (current_rec==0)
  {
    Scan_I2C_Add();
  }
  if (ensureWiFi(12000))
    {
      Serial.println("[WiFi] Connected");
      syncTimeIfWiFi();
    } else 
    {
      Serial.println("[WiFi] Not available this wake");
    }     // set RTC to UTC
  struct tm timeinfo;
  time_t now = time(nullptr);
  gmtime_r(&now, &timeinfo);
  min_v = float(timeinfo.tm_min) + float(timeinfo.tm_sec)/60.0;
  mod = fmod(min_v,time_interval);
  if ((mod<=1)&&(current_rec != prev_rec))
  {
    String ts = iso8601_utc_now();
    Serial.println(ts);   // "...Z"
    collectAndAppend(ts);
    prev_rec = current_rec;
    current_rec=current_rec + 1;
  }
  min_v = float(timeinfo.tm_min) + float(timeinfo.tm_sec)/60.0;
  mod = fmod(min_v,upload_interval);
  if (failed_upload || mod < 1)
  {
    if(ensureWiFi(12000))
    {
      size_t n = countBufferedEntries();
      Serial.printf("Uploading %u buffered entries...\n", (unsigned)n);
      bool ok = uploadBulkToThingSpeak();
      if (ok)
      {
        Serial.println("Upload OK");
        failed_upload = 0;
      }
      else
      {
        Serial.println("Upload Failed");
        failed_upload = 1;
      }
    }
  }
  goToSleep();
}

void loop() {
}
