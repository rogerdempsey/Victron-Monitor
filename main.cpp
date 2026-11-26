// Victron BLE Monitor & NMEA 0183 UDP Gateway - ESP32-S3
//
// Scans Victron BLE advertisements, reads local GPS (4800 baud), Anemometer (4800 baud) 
// & AIS (38400 baud) via MAX3232 RS232-TTL adapters, broadcasts NMEA data via UDP port 10110,
// fetches CHS tide data based on GPS location, and serves a live dashboard & NMEA gateway webpage.

#include <Arduino.h>
#include <string.h>  // strstr, strncmp - used by jsonNumberField/jsonBoolField
#include <stdlib.h>  // strtod - used by jsonNumberField
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <time.h>
#include <sys/time.h>
#include <Preferences.h>
#include "VictronBLE.h"
#include "esp_bt.h" // esp_bt_controller_mem_release() - see setup(), frees unused Classic BT RAM
#include <esp_task_wdt.h> // task watchdog - see setup()/loop(), auto-reboots on a stuck loop()
#include <esp_system.h> // esp_reset_reason() - shown on the /tides page
#include <esp_log.h> // esp_log_level_set() - see setup(), silences ESP-IDF component logging (WiFi/BLE/lwIP)
#include "secrets.h" // WIFI_SSID/PASSWORD, SOLAR_PORT_MAC/KEY, SOLAR_STBD_MAC/KEY, SHUNT_MAC/KEY
#include <OneWire.h>
#include <DallasTemperature.h>
#include <math.h>

// Network hostname - shows up in your router's client list / DHCP leases.
const char* DEVICE_HOSTNAME = "VictronGPS";

// ---------------------------------------------------------------------
// NMEA 0183 Hardware Serial & UDP Broadcast Configuration
// ---------------------------------------------------------------------
HardwareSerial SerialGPS(1);
HardwareSerial SerialAIS(2);
HardwareSerial SerialWind(0);

#define GPS_RX_PIN 17 
#define GPS_TX_PIN 16
#define AIS_RX_PIN 5 
#define AIS_TX_PIN 8
#define WIND_RX_PIN 7 
#define WIND_TX_PIN 6 

// Anemometer bearing calibration offset in degrees (-180.0 to 180.0)
// Adjust this value to compensate for physical mounting alignment.
const double WIND_BEARING_OFFSET_DEG = 175.0;
const double MAG_BEARING_OFFSET_DEG = -43.0;

WiFiUDP udpNmea;
const uint16_t NMEA_UDP_PORT = 10110;

String gpsSerialRxBuf = "";
String aisSerialRxBuf = "";
String windSerialRxBuf = "";

uint32_t gpsMsgCount = 0;
uint32_t aisMsgCount = 0;
uint32_t windMsgCount = 0;

String gpsLastMsg = "";
String aisLastMsg = "";
String windLastMsg = "";

struct {
  bool everSeen = false;
  uint32_t lastSentence = 0;
} gpsLinkStatus;

struct {
  bool everSeen = false;
  uint32_t lastByte = 0;
} aisLinkStatus;

struct {
  bool everSeen = false;
  uint32_t lastSentence = 0;
} windLinkStatus;

bool gpsTimeValid = false;
uint32_t gpsTimeLastSet = 0;

struct {
  bool valid = false;
  uint32_t lastUpdate = 0;
  double lat = 0;
  double lon = 0;
  double speedKnots = 0;
  double courseDeg = 0;
} gpsFix;

struct {
  bool valid = false;
  uint32_t lastUpdate = 0;
  double windAngle = 0;
  double windSpeed = 0;
  char units = 'N';
  char ref = 'R';
} windFix;

// ---------------------------------------------------------------------
// Astronomical Solar Calculation Structure & Function
// ---------------------------------------------------------------------
struct SunTimes {
  bool valid = false;
  time_t civilDawn; // Sun at -6 deg: civil twilight / bright enough to navigate
  time_t sunrise;   // Sun at -0.833 deg
  time_t sunset;    // Sun at -0.833 deg
  time_t civilDusk; // Sun at -6 deg
};

// Convert a UTC struct tm into a time_t Unix timestamp without using TZ
time_t utcMktime(const struct tm& tm) {
    static const int daysBeforeMonth[] = {
        0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334
    };

    int year = tm.tm_year + 1900;
    int month = tm.tm_mon;

    int leapYears = (year - 1969) / 4 - (year - 1901) / 100 + (year - 1601) / 400;
    long days = (year - 1970) * 365 + leapYears + daysBeforeMonth[month] + (tm.tm_mday - 1);

    bool isLeap = (year % 4 == 0 && (year % 100 != 0 || year % 400 == 0));
    if (isLeap && month > 1) {
        days++;
    }

    return (time_t)(days * 86400 + tm.tm_hour * 3600 + tm.tm_min * 60 + tm.tm_sec);
}

SunTimes calculateSunTimes(double lat, double lon, time_t epochUtc) {
  SunTimes result;
  if (lat == 0.0 && lon == 0.0) return result;

  struct tm tmUtc;
  gmtime_r(&epochUtc, &tmUtc);

  int N = tmUtc.tm_yday + 1;

  auto getSunTime = [&](double zenith, bool isRising) -> time_t {
    double lngHour = lon / 15.0;
    double t = N + ((isRising ? 6.0 : 18.0) - lngHour) / 24.0;

    double M = (0.9856 * t) - 3.289;

    double L = M + (1.916 * sin(M * M_PI / 180.0)) + (0.020 * sin(2 * M * M_PI / 180.0)) + 282.634;
    L = fmod(L, 360.0);
    if (L < 0) L += 360.0;

    double RA = atan(0.91764 * tan(L * M_PI / 180.0)) * 180.0 / M_PI;
    RA = fmod(RA, 360.0);
    if (RA < 0) RA += 360.0;

    double Lquadrant  = floor(L / 90.0) * 90.0;
    double RAquadrant = floor(RA / 90.0) * 90.0;
    RA = RA + (Lquadrant - RAquadrant);
    RA /= 15.0;

    double sinDec = 0.39782 * sin(L * M_PI / 180.0);
    double cosDec = cos(asin(sinDec));

    double cosH = (cos(zenith * M_PI / 180.0) - (sinDec * sin(lat * M_PI / 180.0))) / (cosDec * cos(lat * M_PI / 180.0));
    if (cosH > 1.0 || cosH < -1.0) return 0;

    double H = isRising ? (360.0 - acos(cosH) * 180.0 / M_PI) : (acos(cosH) * 180.0 / M_PI);
    H /= 15.0;

    double T = H + RA - (0.06571 * t) - 6.622;
    double UT = T - lngHour;
    
    struct tm tmDay = {};
    tmDay.tm_year = tmUtc.tm_year;
    tmDay.tm_mon  = tmUtc.tm_mon;
    tmDay.tm_mday = tmUtc.tm_mday;
    
    time_t dayStartUtc = utcMktime(tmDay);
    return dayStartUtc + (time_t)(UT * 3600.0);
  };

  result.civilDawn = getSunTime(96.0, true);
  result.sunrise   = getSunTime(90.833, true);
  result.sunset    = getSunTime(90.833, false);
  result.civilDusk = getSunTime(96.0, false);
  result.valid     = (result.sunrise > 0 && result.sunset > 0);

  return result;
}

// ---------------------------------------------------------------------
// Canadian Hydrographic Service (CHS) IWLS Tide Data
// ---------------------------------------------------------------------
struct TideCurvePoint {
  uint32_t timestamp;
  float heightM;
};

struct TideEvent {
  uint32_t timestamp;
  float heightM;
  bool isHigh;
};

const int TIDE_CURVE_MAX = 112; // ~28 hours at 15-min intervals
const int TIDE_EVENTS_MAX = 12;

struct {
  bool valid = false;
  uint32_t lastFetchMs = 0;
  uint32_t lastAttemptMs = 0;
  char stationId[32] = "";
  char stationName[64] = "";
  double stationLat = 0.0;
  double stationLon = 0.0;
  double stationDistKm = 0.0;
  double queryLat = 0.0;
  double queryLon = 0.0;

  TideCurvePoint curve[TIDE_CURVE_MAX];
  int curveCount = 0;

  TideEvent events[TIDE_EVENTS_MAX];
  int eventCount = 0;
} tideData;

const uint32_t TIDE_REFRESH_INTERVAL_MS = 30UL * 60 * 1000UL; // 30 minutes
const uint32_t TIDE_RETRY_INTERVAL_MS   = 2UL * 60 * 1000UL;  // 2 minutes on failure
const double   TIDE_STATION_MOVED_KM    = 10.0;               // Re-resolve nearest station if moved > 10 km

// Human-readable status of the tide pipeline. Shown on the /tides page because the
// USB serial console is unusable (UART0 is reassigned to the anemometer in setup()).
char tideStatus[320] = "boot - tide task not run yet";
#define TIDE_STATUS(...) snprintf(tideStatus, sizeof(tideStatus), __VA_ARGS__)

const char* resetReasonName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_SW:        return "software restart";
    case ESP_RST_PANIC:     return "PANIC / crash";
    case ESP_RST_INT_WDT:   return "interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "task watchdog";
    case ESP_RST_WDT:       return "other watchdog";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_DEEPSLEEP: return "deep sleep wake";
    default:                return "other/unknown";
  }
}

double haversineKm(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371.0;
  double dLat = (lat2 - lat1) * M_PI / 180.0;
  double dLon = (lon2 - lon1) * M_PI / 180.0;
  double a = sin(dLat / 2.0) * sin(dLat / 2.0) +
             cos(lat1 * M_PI / 180.0) * cos(lat2 * M_PI / 180.0) *
             sin(dLon / 2.0) * sin(dLon / 2.0);
  double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
  return R * c;
}

// Parse ISO-8601 UTC timestamp like "2026-11-20T16:30:00Z" into Unix epoch
time_t parseIso8601Utc(const char* str) {
  if (!str || strlen(str) < 19) return 0;
  struct tm t = {};
  if (sscanf(str, "%4d-%2d-%2dT%2d:%2d:%2d",
             &t.tm_year, &t.tm_mon, &t.tm_mday,
             &t.tm_hour, &t.tm_min, &t.tm_sec) != 6) {
    return 0;
  }
  t.tm_year -= 1900;
  t.tm_mon -= 1;
  return utcMktime(t);
}

void formatIso8601Utc(time_t epoch, char* out, size_t outSize) {
  struct tm tmUtc;
  gmtime_r(&epoch, &tmUtc);
  snprintf(out, outSize, "%04d-%02d-%02dT%02d:%02d:%02dZ",
           tmUtc.tm_year + 1900, tmUtc.tm_mon + 1, tmUtc.tm_mday,
           tmUtc.tm_hour, tmUtc.tm_min, tmUtc.tm_sec);
}

// Find nearest CHS IWLS station from GPS coordinates by streaming the station list
bool resolveNearestChsStation(double lat, double lon) {
  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(15000);

  HTTPClient http;
  http.useHTTP10(true);  // no chunked encoding, so the raw stream is clean JSON
  http.setConnectTimeout(8000);  // keep < 20 s task watchdog even if the GET stalls
  http.setTimeout(8000);

  // CHS IWLS stations endpoint, filtered to stations with water level predictions
  // (add &chs-region-code=PAC to restrict to the BC coast)
  const char* url = "https://api-iwls.dfo-mpo.gc.ca/api/v1/stations?time-series-code=wlp";
  if (!http.begin(client, url)) {
    Serial.println("[TIDE] Failed to begin station lookup HTTP");
    TIDE_STATUS("station lookup: http.begin failed");
    return false;
  }

  esp_task_wdt_reset();
  int httpCode = http.GET();
  esp_task_wdt_reset();

  if (httpCode != HTTP_CODE_OK) {
    Serial.printf("[TIDE] Station lookup HTTP error: %d\n", httpCode);
    {
      // -1 = TCP/TLS connect failed. Work out whether it is DNS, no internet, or TLS/heap.
      char tlsErr[96] = "";
      client.lastError(tlsErr, sizeof(tlsErr));
      IPAddress dnsIp;
      bool dnsOk = WiFi.hostByName("api-iwls.dfo-mpo.gc.ca", dnsIp) == 1;
      TIDE_STATUS("lookup HTTP %d (%s); dns=%s %s; heap free=%u maxblk=%u psram=%u; tls=[%s]",
                  httpCode, HTTPClient::errorToString(httpCode).c_str(),
                  dnsOk ? "ok" : "FAIL", dnsOk ? dnsIp.toString().c_str() : "",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap(),
                  (unsigned)ESP.getPsramSize(), tlsErr);
    }
    http.end();
    return false;
  }

  WiFiClient* stream = http.getStreamPtr();
  double bestDist = 1e9;
  char bestId[32] = "";
  char bestName[64] = "";
  double bestLat = 0.0, bestLon = 0.0;

  // Stream object-by-object so we never allocate the entire JSON array in RAM
  String obj = "";
  int depth = 0;
  bool inString = false;
  bool escaped = false;
  uint32_t startMs = millis();

  while (http.connected() || stream->available()) {
    if (millis() - startMs > 25000) break;
    esp_task_wdt_reset();

    if (!stream->available()) {
      delay(2);
      continue;
    }

    char c = (char)stream->read();
    if (escaped) {
      escaped = false;
      if (depth > 0) obj += c;
      continue;
    }
    if (c == '\\' && inString) {
      escaped = true;
      if (depth > 0) obj += c;
      continue;
    }
    if (c == '"') {
      inString = !inString;
    }

    if (!inString) {
      if (c == '{') {
        if (depth == 0) obj = "";
        depth++;
      }
    }

    if (depth > 0) {
      obj += c;
    }

    if (!inString && c == '}') {
      depth--;
      if (depth == 0 && obj.length() > 20) {
        // Check if station has wlp (water level prediction) time series
        if (obj.indexOf("\"wlp\"") >= 0) {
          int idPos = obj.indexOf("\"id\":\"");
          int namePos = obj.indexOf("\"officialName\":\"");
          int latPos = obj.indexOf("\"latitude\":");
          int lonPos = obj.indexOf("\"longitude\":");

          if (idPos >= 0 && namePos >= 0 && latPos >= 0 && lonPos >= 0) {
            idPos += 6;
            int idEnd = obj.indexOf('"', idPos);
            namePos += 16;
            int nameEnd = obj.indexOf('"', namePos);

            double sLat = strtod(obj.c_str() + latPos + 11, nullptr);
            double sLon = strtod(obj.c_str() + lonPos + 12, nullptr);

            if (idEnd > idPos && nameEnd > namePos && (sLat != 0.0 || sLon != 0.0)) {
              double dist = haversineKm(lat, lon, sLat, sLon);
              if (dist < bestDist) {
                bestDist = dist;
                String idStr = obj.substring(idPos, idEnd);
                String nameStr = obj.substring(namePos, nameEnd);
                strncpy(bestId, idStr.c_str(), sizeof(bestId) - 1);
                bestId[sizeof(bestId) - 1] = '\0';
                strncpy(bestName, nameStr.c_str(), sizeof(bestName) - 1);
                bestName[sizeof(bestName) - 1] = '\0';
                bestLat = sLat;
                bestLon = sLon;
              }
            }
          }
        }
        obj = "";
      }
    }
  }

  http.end();

  if (bestId[0] != '\0') {
    strncpy(tideData.stationId, bestId, sizeof(tideData.stationId));
    strncpy(tideData.stationName, bestName, sizeof(tideData.stationName));
    tideData.stationLat = bestLat;
    tideData.stationLon = bestLon;
    tideData.stationDistKm = bestDist;
    tideData.queryLat = lat;
    tideData.queryLon = lon;
    Serial.printf("[TIDE] Nearest CHS station: %s (%s) - %.1f km away\n",
                  tideData.stationName, tideData.stationId, tideData.stationDistKm);
    TIDE_STATUS("station %s found (%.1f km), fetching tide data", tideData.stationName, tideData.stationDistKm);
    return true;
  }

  Serial.println("[TIDE] No CHS station found with wlp series");
  TIDE_STATUS("station list downloaded but no wlp station could be parsed (timeout or bad JSON)");
  return false;
}

bool fetchChsSeries(const char* stationId, const char* seriesCode, time_t fromEpoch, time_t toEpoch, String& outBody) {
  char fromStr[32], toStr[32];
  formatIso8601Utc(fromEpoch, fromStr, sizeof(fromStr));
  formatIso8601Utc(toEpoch, toStr, sizeof(toStr));

  char url[300];
  if (strcmp(seriesCode, "wlp") == 0) {
    snprintf(url, sizeof(url),
             "https://api-iwls.dfo-mpo.gc.ca/api/v1/stations/%s/data?time-series-code=%s&from=%s&to=%s&resolution=FIFTEEN_MINUTES",
             stationId, seriesCode, fromStr, toStr);
  } else {
    snprintf(url, sizeof(url),
             "https://api-iwls.dfo-mpo.gc.ca/api/v1/stations/%s/data?time-series-code=%s&from=%s&to=%s",
             stationId, seriesCode, fromStr, toStr);
  }

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(8000);

  HTTPClient http;
  http.setConnectTimeout(8000);  // keep < 20 s task watchdog
  http.setTimeout(8000);

  if (!http.begin(client, url)) {
    TIDE_STATUS("%s fetch: http.begin failed", seriesCode);
    return false;
  }

  esp_task_wdt_reset();
  int code = http.GET();
  esp_task_wdt_reset();

  if (code != HTTP_CODE_OK) {
    Serial.printf("[TIDE] Fetch %s HTTP error: %d\n", seriesCode, code);
    TIDE_STATUS("%s fetch HTTP error %d (%s)", seriesCode, code, HTTPClient::errorToString(code).c_str());
    http.end();
    return false;
  }

  outBody = http.getString();
  http.end();
  if (outBody.length() <= 2) {
    TIDE_STATUS("%s fetch: empty body (%u bytes, heap %u)", seriesCode,
                (unsigned)outBody.length(), (unsigned)ESP.getFreeHeap());
  }
  return outBody.length() > 2;
}

void parseChsCurveJson(const String& json) {
  tideData.curveCount = 0;
  const char* p = json.c_str();
  while ((p = strstr(p, "\"eventDate\":\"")) != nullptr && tideData.curveCount < TIDE_CURVE_MAX) {
    p += 13;
    time_t ts = parseIso8601Utc(p);
    const char* valPtr = strstr(p, "\"value\":");
    if (!valPtr) break;
    float val = (float)strtod(valPtr + 8, nullptr);
    if (ts > 1700000000) {
      tideData.curve[tideData.curveCount].timestamp = (uint32_t)ts;
      tideData.curve[tideData.curveCount].heightM = val;
      tideData.curveCount++;
    }
    p = valPtr + 8;
  }
}

void parseChsHiloJson(const String& json) {
  tideData.eventCount = 0;
  const char* p = json.c_str();
  while ((p = strstr(p, "\"eventDate\":\"")) != nullptr && tideData.eventCount < TIDE_EVENTS_MAX) {
    p += 13;
    time_t ts = parseIso8601Utc(p);
    const char* valPtr = strstr(p, "\"value\":");
    if (!valPtr) break;
    float val = (float)strtod(valPtr + 8, nullptr);

    if (ts > 1700000000) {
      tideData.events[tideData.eventCount].timestamp = (uint32_t)ts;
      tideData.events[tideData.eventCount].heightM = val;
      tideData.events[tideData.eventCount].isHigh = false; // classified below
      tideData.eventCount++;
    }
    p = valPtr + 8;
  }

  // Classify each event as High or Low by comparing against adjacent events
  for (int i = 0; i < tideData.eventCount; i++) {
    if (tideData.eventCount == 1) {
      tideData.events[i].isHigh = true;
    } else if (i == 0) {
      tideData.events[i].isHigh = tideData.events[i].heightM > tideData.events[i + 1].heightM;
    } else {
      tideData.events[i].isHigh = tideData.events[i].heightM > tideData.events[i - 1].heightM;
    }
  }
}

void pollTides() {
  uint32_t nowMs = millis();
  static uint32_t lastDiagMs = 0;
  time_t nowEpoch = time(nullptr);

  if (nowMs - lastDiagMs >= 10000UL) {
    lastDiagMs = nowMs;
    Serial.printf("[TIDE] diag: gpsFix=%d (%.5f,%.5f) wifi=%d epoch=%ld lastAttempt=%lu valid=%d\n",
                  gpsFix.valid ? 1 : 0,
                  gpsFix.lat,
                  gpsFix.lon,
                  (WiFi.status() == WL_CONNECTED) ? 1 : 0,
                  (long)nowEpoch,
                  (unsigned long)tideData.lastAttemptMs,
                  tideData.valid ? 1 : 0);
  }

  if (!gpsFix.valid) { TIDE_STATUS("waiting for GPS fix"); return; }
  if (WiFi.status() != WL_CONNECTED) { TIDE_STATUS("WiFi not connected"); return; }
  if (nowEpoch < 1700000000) { TIDE_STATUS("waiting for valid clock (NTP/GPS time)"); return; }

  // Check if we moved significantly from last station query
  bool movedFar = (tideData.stationId[0] != '\0') &&
                  (haversineKm(gpsFix.lat, gpsFix.lon, tideData.queryLat, tideData.queryLon) > TIDE_STATION_MOVED_KM);

  if (tideData.valid && !movedFar && (nowMs - tideData.lastFetchMs < TIDE_REFRESH_INTERVAL_MS)) {
    return;
  }
  if (!tideData.valid && tideData.lastAttemptMs != 0 && (nowMs - tideData.lastAttemptMs < TIDE_RETRY_INTERVAL_MS)) {
    return;
  }

  tideData.lastAttemptMs = nowMs;
  TIDE_STATUS("attempt in progress (if this stays and device resets, the fetch crashed)");

  if (tideData.stationId[0] == '\0' || movedFar) {
    if (!resolveNearestChsStation(gpsFix.lat, gpsFix.lon)) {
      return;
    }
  }

  // Fetch 24h curve (-3h to +21h) and high/low extremes (-6h to +30h)
  String curveJson, hiloJson;
  bool okCurve = fetchChsSeries(tideData.stationId, "wlp", nowEpoch - 3 * 3600, nowEpoch + 21 * 3600, curveJson);
  bool okHilo  = fetchChsSeries(tideData.stationId, "wlp-hilo", nowEpoch - 6 * 3600, nowEpoch + 30 * 3600, hiloJson);

  if (okCurve && okHilo) {
    parseChsCurveJson(curveJson);
    parseChsHiloJson(hiloJson);
    Serial.printf("[TIDE] parsed curve=%d hilo=%d (bodies %u / %u bytes)\n",
                  tideData.curveCount, tideData.eventCount,
                  (unsigned)curveJson.length(), (unsigned)hiloJson.length());
    TIDE_STATUS("parsed curve=%d hilo=%d (bodies %u/%u bytes)",
                tideData.curveCount, tideData.eventCount,
                (unsigned)curveJson.length(), (unsigned)hiloJson.length());
    if (tideData.curveCount > 0 && tideData.eventCount > 0) {
      tideData.valid = true;
      tideData.lastFetchMs = millis();
      Serial.printf("[TIDE] Updated %s: %d curve pts, %d hilo events\n",
                    tideData.stationName, tideData.curveCount, tideData.eventCount);
    }
  } else {
    Serial.printf("[TIDE] fetch failed: curve=%d hilo=%d heap=%u\n",
                  okCurve ? 1 : 0, okHilo ? 1 : 0, (unsigned)ESP.getFreeHeap());
  }
}

// ---------------------------------------------------------------------
// 24-Hour History Structures & Global Variables
// ---------------------------------------------------------------------
const uint32_t SOLAR_24H_INTERVAL_MS = 10UL * 60 * 1000UL;
const int SOLAR_24H_SIZE = 144;
struct SolarHistoryPoint {
  uint32_t timestamp;
  float portCurrent;
  float stbdCurrent;
};
SolarHistoryPoint solar24hHistory[SOLAR_24H_SIZE];
int solar24hHead = 0;
int solar24hCount = 0;
uint32_t lastSolar24hSampleAt = 0;

const uint32_t SHUNT_24H_INTERVAL_MS = 10UL * 60 * 1000UL;
const int SHUNT_24H_SIZE = 144;
struct ShuntHistoryPoint {
  uint32_t timestamp;
  float current;
};
ShuntHistoryPoint shunt24hHistory[SHUNT_24H_SIZE];
int shunt24hHead = 0;
int shunt24hCount = 0;
uint32_t lastShunt24hSampleAt = 0;

float shuntSumCurrent = 0;
uint32_t shuntSampleCount = 0;

const uint32_t TEMP_24H_INTERVAL_MS = 10UL * 60 * 1000UL;
const int TEMP_24H_SIZE = 144;
struct TempHistoryPoint {
  uint32_t timestamp;
  float cabin1;
  float cabin2;
  float outside;
};
TempHistoryPoint temp24hHistory[TEMP_24H_SIZE];
int temp24hHead = 0;
int temp24hCount = 0;
uint32_t lastTemp24hSampleAt = 0;

const uint32_t WIND_24H_INTERVAL_MS = 10UL * 60 * 1000UL;
const int WIND_24H_SIZE = 144;
struct WindHistoryPoint {
  uint32_t timestamp;
  float speed;     // Instantaneous wind speed at sample time
  float maxSpeed;  // Peak gust recorded during the 10-minute interval
  float angle;
};
WindHistoryPoint wind24hHistory[WIND_24H_SIZE];
int wind24hHead = 0;
int wind24hCount = 0;
uint32_t lastWind24hSampleAt = 0;
float windIntervalMaxSpeed = 0.0f;

// ---------------------------------------------------------------------
// Persistent 30-Day Solar & Engine Yield / Peak Storage (NVS)
// ---------------------------------------------------------------------
Preferences prefs;

struct SolarDailyPoint {
  uint32_t epochDay;
  float portMaxAmps;
  float stbdMaxAmps;
  float portYieldAh;
  float stbdYieldAh;
  float engineYieldAh;
};

const int SOLAR_30D_SIZE = 30;
SolarDailyPoint solar30dHistory[SOLAR_30D_SIZE];
int solar30dCount = 0;
uint32_t lastEpochDay = 0;

String nmeaField(const String &s, int fieldIndex) {
  int star = s.indexOf('*');
  String body = (star >= 0) ? s.substring(0, star) : s;

  int start = 0;
  for (int i = 0; i < fieldIndex; i++) {
    int c = body.indexOf(',', start);
    if (c < 0) return "";
    start = c + 1;
  }
  int end = body.indexOf(',', start);
  if (end < 0) end = body.length();
  return body.substring(start, end);
}

void maybeUpdateGpsTime(const String &line) {
  if (line.length() < 6 || line.charAt(0) != '$') return;
  if (line.substring(3, 6) != "RMC") return;
  if (nmeaField(line, 2) != "A") return;

  String timeField = nmeaField(line, 1);
  String dateField = nmeaField(line, 9);
  if (timeField.length() < 6 || dateField.length() < 6) return;

  struct tm t = {};
  t.tm_hour = timeField.substring(0, 2).toInt();
  t.tm_min  = timeField.substring(2, 4).toInt();
  t.tm_sec  = timeField.substring(4, 6).toInt();
  t.tm_mday = dateField.substring(0, 2).toInt();
  t.tm_mon  = dateField.substring(2, 4).toInt() - 1;
  t.tm_year = dateField.substring(4, 6).toInt() + 100;

  time_t utcEpoch = utcMktime(t);
  if (utcEpoch < 1700000000) return;

  bool firstTimeSync = !gpsTimeValid;

  struct timeval tv = { .tv_sec = utcEpoch, .tv_usec = 0 };
  settimeofday(&tv, nullptr);
  gpsTimeValid = true;
  gpsTimeLastSet = millis();

  if (firstTimeSync) {
    uint32_t oldTimeSec = millis() / 1000;
    int32_t timeDelta = (int32_t)utcEpoch - (int32_t)oldTimeSec;

    for (int i = 0; i < solar24hCount; i++) solar24hHistory[i].timestamp += timeDelta;
    for (int i = 0; i < shunt24hCount; i++) shunt24hHistory[i].timestamp += timeDelta;
    for (int i = 0; i < temp24hCount; i++) temp24hHistory[i].timestamp += timeDelta;
    for (int i = 0; i < wind24hCount; i++) wind24hHistory[i].timestamp += timeDelta;
  }
}

double nmeaCoordToDecimal(const String &field, char hemisphere) {
  if (field.length() < 4) return 0;
  int degLen = (hemisphere == 'E' || hemisphere == 'W') ? 3 : 2;
  double deg = field.substring(0, degLen).toDouble();
  double minutes = field.substring(degLen).toDouble();
  double decimal = deg + minutes / 60.0;
  if (hemisphere == 'S' || hemisphere == 'W') decimal = -decimal;
  return decimal;
}

void maybeUpdateGpsPosition(const String &line) {
  if (line.length() < 6 || line.charAt(0) != '$') return;
  if (line.substring(3, 6) != "RMC") return;
  if (nmeaField(line, 2) != "A") return;

  String latField = nmeaField(line, 3);
  String nsField   = nmeaField(line, 4);
  String lonField = nmeaField(line, 5);
  String ewField   = nmeaField(line, 6);
  String speedField = nmeaField(line, 7);
  String courseField = nmeaField(line, 8);
  if (latField.length() < 4 || lonField.length() < 4) return;

  gpsFix.lat = nmeaCoordToDecimal(latField, nsField.charAt(0));
  gpsFix.lon = nmeaCoordToDecimal(lonField, ewField.charAt(0));
  gpsFix.speedKnots = speedField.toDouble();
  gpsFix.courseDeg = courseField.toDouble();
  gpsFix.valid = true;
  gpsFix.lastUpdate = millis();
}

void maybeUpdateWindData(const String &line) {
  if (line.length() < 6 || line.charAt(0) != '$') return;
  if (line.substring(3, 6) != "MWV") return;

  String angleStr = nmeaField(line, 1);
  String refStr   = nmeaField(line, 2);
  String speedStr = nmeaField(line, 3);
  String unitStr  = nmeaField(line, 4);
  String statusStr = nmeaField(line, 5);

  if (statusStr.length() > 0 && statusStr != "A") return;
  if (angleStr.length() == 0 || speedStr.length() == 0) return;

  double rawAngle = angleStr.toDouble();
  double adjustedAngle = rawAngle + WIND_BEARING_OFFSET_DEG;
  while (adjustedAngle >= 360.0) adjustedAngle -= 360.0;
  while (adjustedAngle < 0.0) adjustedAngle += 360.0;

  windFix.windAngle = adjustedAngle;
  windFix.windSpeed = speedStr.toDouble();
  if ((float)windFix.windSpeed > windIntervalMaxSpeed) {
    windIntervalMaxSpeed = (float)windFix.windSpeed;
  }
  if (refStr.length() > 0) windFix.ref = refStr.charAt(0);
  if (unitStr.length() > 0) windFix.units = unitStr.charAt(0);
  windFix.valid = true;
  windFix.lastUpdate = millis();
}

void processNmeaSentence(const String &line) {
  uint32_t now = millis();
  if (line.startsWith("$")) {
    if (line.substring(3, 6) == "MWV") {
      windLinkStatus.everSeen = true;
      windLinkStatus.lastSentence = now;
      maybeUpdateWindData(line);
    } else {
      gpsLinkStatus.everSeen = true;
      gpsLinkStatus.lastSentence = now;
      maybeUpdateGpsTime(line);
      maybeUpdateGpsPosition(line);
    }
  } else if (line.startsWith("!")) {
    aisLinkStatus.everSeen = true;
    aisLinkStatus.lastByte = now;
  }
}

// ---------------------------------------------------------------------
// Serial Polling & UDP Broadcast Forwarding
// ---------------------------------------------------------------------
void pollGpsSerial() {
  while (SerialGPS.available() > 0) {
    char c = SerialGPS.read();
    if (c == '\r') continue;
    if (c == '\n') {
      gpsSerialRxBuf.trim();
      if (gpsSerialRxBuf.length() > 0) {
        gpsMsgCount++;
        gpsLastMsg = gpsSerialRxBuf;
        processNmeaSentence(gpsSerialRxBuf);

        // Broadcast via UDP on port 10110
        udpNmea.beginPacket(IPAddress(255, 255, 255, 255), NMEA_UDP_PORT);
        udpNmea.print(gpsSerialRxBuf);
        udpNmea.print("\r\n");
        udpNmea.endPacket();
      }
      gpsSerialRxBuf = "";
    } else {
      gpsSerialRxBuf += c;
      if (gpsSerialRxBuf.length() > 256) gpsSerialRxBuf = "";
    }
  }
}

void pollAisSerial() {
  while (SerialAIS.available() > 0) {
    char c = SerialAIS.read();
    if (c == '\r') continue;
    if (c == '\n') {
      aisSerialRxBuf.trim();
      if (aisSerialRxBuf.length() > 0) {
        aisMsgCount++;
        aisLastMsg = aisSerialRxBuf;
        processNmeaSentence(aisSerialRxBuf);

        // Broadcast via UDP on port 10110
        udpNmea.beginPacket(IPAddress(255, 255, 255, 255), NMEA_UDP_PORT);
        udpNmea.print(aisSerialRxBuf);
        udpNmea.print("\r\n");
        udpNmea.endPacket();
      }
      aisSerialRxBuf = "";
    } else {
      aisSerialRxBuf += c;
      if (aisSerialRxBuf.length() > 256) aisSerialRxBuf = "";
    }
  }
}

// Helper function to calculate NMEA checksum
uint8_t calculateNmeaChecksum(const char* sentence) {
  uint8_t checksum = 0;
  // Skip '$' if present
  int i = 0;
  if (sentence[0] == '$' || sentence[0] == '!') i = 1;
  while (sentence[i] != '\0' && sentence[i] != '*') {
    checksum ^= sentence[i];
    i++;
  }
  return checksum;
}

void pollWindSerial() {
  while (SerialWind.available() > 0) {
    char c = SerialWind.read();
    if (c == '\r') continue;
    if (c == '\n') {
      windSerialRxBuf.trim();
      if (windSerialRxBuf.length() > 0) {
        windMsgCount++;
        
        String broadcastSentence = windSerialRxBuf;

        // If it's an MWV sentence, apply offset and rebuild sentence
        if (windSerialRxBuf.startsWith("$") && windSerialRxBuf.substring(3, 6) == "MWV") {
          String angleStr = nmeaField(windSerialRxBuf, 1);
          String refStr   = nmeaField(windSerialRxBuf, 2);
          String speedStr = nmeaField(windSerialRxBuf, 3);
          String unitStr  = nmeaField(windSerialRxBuf, 4);
          String statusStr = nmeaField(windSerialRxBuf, 5);

          if (angleStr.length() > 0 && speedStr.length() > 0) {
            double rawAngle = angleStr.toDouble();
            double adjustedAngle = rawAngle + WIND_BEARING_OFFSET_DEG;
            while (adjustedAngle >= 360.0) adjustedAngle -= 360.0;
            while (adjustedAngle < 0.0) adjustedAngle += 360.0;

            // Extract talker ID (e.g., "II" from "$IIMWV")
            String talker = windSerialRxBuf.substring(1, 3);
            
            // Rebuild sentence body without checksum
            char bodyBuf[64];
            snprintf(bodyBuf, sizeof(bodyBuf), "%sMWV,%.1f,%s,%s,%s,%s",
                     talker.c_str(), adjustedAngle, refStr.c_str(), speedStr.c_str(), unitStr.c_str(), statusStr.length() ? statusStr.c_str() : "A");

            // Calculate new checksum
            uint8_t cksum = calculateNmeaChecksum(bodyBuf);
            
            // Assemble final sentence
            char finalBuf[80];
            snprintf(finalBuf, sizeof(finalBuf), "$%s*%02X", bodyBuf, cksum);
            broadcastSentence = String(finalBuf);
          }
        }

        windLastMsg = broadcastSentence;
        processNmeaSentence(windSerialRxBuf); // Process raw or adjusted locally

        // Broadcast adjusted sentence via UDP on port 10110
        udpNmea.beginPacket(IPAddress(255, 255, 255, 255), NMEA_UDP_PORT);
        udpNmea.print(broadcastSentence);
        udpNmea.print("\r\n");
        udpNmea.endPacket();
      }
      windSerialRxBuf = "";
    } else {
      windSerialRxBuf += c;
      if (windSerialRxBuf.length() > 256) windSerialRxBuf = "";
    }
  }
}

VictronBLE victron;
WebServer server(80);
bool otaInProgress = false;

struct SolarDataHolder {
  bool valid = false;
  uint32_t lastUpdate = 0;
  int8_t rssi = 0;
  VictronSolarData data;
};

SolarDataHolder solarPortLatest;
SolarDataHolder solarStbdLatest;

struct {
  bool valid = false;
  uint32_t lastUpdate = 0;
  int8_t rssi = 0;
  VictronBatteryData data;
} shuntLatest;

const uint32_t SOLAR_CURRENT_BUCKET_MS = 10UL * 60 * 1000UL;
const int SOLAR_CURRENT_NUM_BUCKETS = 60;

struct SolarCurrentTracker {
  double maxCurrent[SOLAR_CURRENT_NUM_BUCKETS] = {0};
  uint32_t bucketEpoch[SOLAR_CURRENT_NUM_BUCKETS] = {0};
};

SolarCurrentTracker solarPortHistoryTracker;
SolarCurrentTracker solarStbdHistoryTracker;

void recordSolarCurrentSample(SolarCurrentTracker &tracker, double amps, uint32_t now) {
  uint32_t epoch = now / SOLAR_CURRENT_BUCKET_MS + 1;
  int idx = epoch % SOLAR_CURRENT_NUM_BUCKETS;
  if (tracker.bucketEpoch[idx] != epoch) {
    tracker.bucketEpoch[idx] = epoch;
    tracker.maxCurrent[idx] = amps;
  } else if (amps > tracker.maxCurrent[idx]) {
    tracker.maxCurrent[idx] = amps;
  }
}

double solarMaxCurrentLast10h(const SolarCurrentTracker &tracker, uint32_t now) {
  uint32_t currentEpoch = now / SOLAR_CURRENT_BUCKET_MS + 1;
  double best = 0;
  bool any = false;
  for (int i = 0; i < SOLAR_CURRENT_NUM_BUCKETS; i++) {
    uint32_t epoch = tracker.bucketEpoch[i];
    if (epoch == 0) continue;
    if (currentEpoch - epoch >= (uint32_t)SOLAR_CURRENT_NUM_BUCKETS) continue;
    if (!any || tracker.maxCurrent[i] > best) {
      best = tracker.maxCurrent[i];
      any = true;
    }
  }
  return any ? best : 0;
}

IPAddress HEATER_IP(192, 168, 8, 65);
const uint16_t TELEMETRY_UDP_PORT = 2000;
WiFiUDP telemetryUdp;
char telemetryBuf[384];

struct {
  bool valid = false;
  uint32_t lastUpdate = 0;
  double rateLph = 0;
  double todayLiters = 0;
  double totalLiters = 0;
  uint32_t pulses = 0;
  bool tankSeen = false;
  bool tankStale = false;
  double tankPct = -1;
  double tankCapacityLiters = -1;
  bool headingValid = false;
  uint32_t headingLastUpdate = 0;
  double headingDeg = 0;
} heaterLatest;

const uint32_t TANK_LEVEL_BUCKET_MS = 2UL * 60 * 1000UL;
const int TANK_LEVEL_NUM_BUCKETS = 30;

struct {
  double maxPct[TANK_LEVEL_NUM_BUCKETS] = {0};
  uint32_t bucketEpoch[TANK_LEVEL_NUM_BUCKETS] = {0};
} tankLevelHistory;

void recordTankLevelSample(double pct, uint32_t now) {
  uint32_t epoch = now / TANK_LEVEL_BUCKET_MS + 1;
  int idx = epoch % TANK_LEVEL_NUM_BUCKETS;
  if (tankLevelHistory.bucketEpoch[idx] != epoch) {
    tankLevelHistory.bucketEpoch[idx] = epoch;
    tankLevelHistory.maxPct[idx] = pct;
  } else if (pct > tankLevelHistory.maxPct[idx]) {
    tankLevelHistory.maxPct[idx] = pct;
  }
}

double tankLevelMaxLast1h(uint32_t now) {
  uint32_t currentEpoch = now / TANK_LEVEL_BUCKET_MS + 1;
  double best = -1;
  for (int i = 0; i < TANK_LEVEL_NUM_BUCKETS; i++) {
    uint32_t epoch = tankLevelHistory.bucketEpoch[i];
    if (epoch == 0) continue;
    if (currentEpoch - epoch >= (uint32_t)TANK_LEVEL_NUM_BUCKETS) continue;
    if (tankLevelHistory.maxPct[i] > best) best = tankLevelHistory.maxPct[i];
  }
  return best;
}

double jsonNumberField(const String &json, const char* key) {
  char needle[40];
  int nlen = snprintf(needle, sizeof(needle), "\"%s\":", key);
  const char* hit = strstr(json.c_str(), needle);
  if (!hit) return 0;
  const char* p = hit + nlen;
  const char* start = p;
  while (*p && (isDigit(*p) || *p == '.' || *p == '-')) p++;
  if (p == start) return 0;
  return strtod(start, nullptr);
}

bool jsonBoolField(const String &json, const char* key) {
  char needle[40];
  int nlen = snprintf(needle, sizeof(needle), "\"%s\":", key);
  const char* hit = strstr(json.c_str(), needle);
  if (!hit) return false;
  return strncmp(hit + nlen, "true", 4) == 0;
}

void pollTelemetry() {
  int packetSize = telemetryUdp.parsePacket();
  if (packetSize <= 0) return;
  int len = telemetryUdp.read(telemetryBuf, sizeof(telemetryBuf) - 1);
  if (len <= 0) return;
  telemetryBuf[len] = '\0';
  IPAddress sender = telemetryUdp.remoteIP();
  String payload(telemetryBuf);

  if (sender == HEATER_IP) {
    heaterLatest.rateLph    = jsonNumberField(payload, "rate_lph");
    heaterLatest.todayLiters = jsonNumberField(payload, "today_l");
    heaterLatest.totalLiters = jsonNumberField(payload, "total_l");
    heaterLatest.pulses     = (uint32_t)jsonNumberField(payload, "pulses");
    heaterLatest.tankSeen   = jsonBoolField(payload, "tank_seen");
    heaterLatest.tankStale  = jsonBoolField(payload, "tank_stale");
    heaterLatest.tankPct    = jsonNumberField(payload, "tank_pct");
    heaterLatest.tankCapacityLiters = jsonNumberField(payload, "tank_capacity_l");
    heaterLatest.lastUpdate = millis();
    heaterLatest.valid = true;

    if (heaterLatest.tankSeen && !heaterLatest.tankStale) {
      recordTankLevelSample(heaterLatest.tankPct, heaterLatest.lastUpdate);
    }

    bool hdgSeen  = jsonBoolField(payload, "heading_seen");
    bool hdgStale = jsonBoolField(payload, "heading_stale");
    bool hasMagKey = payload.indexOf("\"hdg_mag_deg\":") >= 0;
    bool hasDegKey = payload.indexOf("\"heading_deg\":") >= 0;

    if ((hasMagKey || hasDegKey) && hdgSeen && !hdgStale) {
      double rawHdg = hasMagKey ? jsonNumberField(payload, "hdg_mag_deg")
                                : jsonNumberField(payload, "heading_deg");
      double hdg = rawHdg + MAG_BEARING_OFFSET_DEG;
      while (hdg >= 360.0) hdg -= 360.0;
      while (hdg < 0.0) hdg += 360.0;
      heaterLatest.headingDeg = hdg;
      heaterLatest.headingValid = true;
      heaterLatest.headingLastUpdate = heaterLatest.lastUpdate;

      char bodyBuf[64];
      snprintf(bodyBuf, sizeof(bodyBuf), "IIHDG,%.1f,,,0.0,W", heaterLatest.headingDeg);
      uint8_t cksum = calculateNmeaChecksum(bodyBuf);

      char finalBuf[80];
      snprintf(finalBuf, sizeof(finalBuf), "$%s*%02X\r\n", bodyBuf, cksum);

      udpNmea.beginPacket(IPAddress(255, 255, 255, 255), NMEA_UDP_PORT);
      udpNmea.print(finalBuf);
      udpNmea.endPacket();
    }
  }
}

#define TEMP_PROBE_PIN 4
OneWire oneWire(TEMP_PROBE_PIN);
DallasTemperature tempSensors(&oneWire);

const int TEMP_PROBE_COUNT = 3;
const char* TEMP_PROBE_NAMES[TEMP_PROBE_COUNT] = {"Cabin1", "Cabin2", "Outside"};

const uint8_t TEMP_PROBE_SERIAL[TEMP_PROBE_COUNT][6] = {
  {0xD6, 0x5C, 0x94, 0x97, 0x0E, 0x03},
  {0x0E, 0x0A, 0x94, 0x97, 0x09, 0x03},
  {0x84, 0x11, 0x94, 0x97, 0x01, 0x03},
};
DeviceAddress tempProbeAddr[TEMP_PROBE_COUNT];

const uint32_t TEMP_POLL_INTERVAL_MS = 10000;
const uint32_t TEMP_CONVERSION_MS = 750;

struct {
  bool valid = false;
  uint32_t lastUpdate = 0;
  double celsius[TEMP_PROBE_COUNT] = {DEVICE_DISCONNECTED_C, DEVICE_DISCONNECTED_C, DEVICE_DISCONNECTED_C};
} tempLatest;

uint32_t lastTempPollStart = 0;
bool tempConversionPending = false;

void pollTemps() {
  uint32_t now = millis();
  if (!tempConversionPending) {
    if (now - lastTempPollStart < TEMP_POLL_INTERVAL_MS) return;
    lastTempPollStart = now;
    tempSensors.requestTemperatures();
    tempConversionPending = true;
    return;
  }
  if (now - lastTempPollStart < TEMP_CONVERSION_MS) return;
  for (int i = 0; i < TEMP_PROBE_COUNT; i++) {
    tempLatest.celsius[i] = tempSensors.getTempC(tempProbeAddr[i]);
  }
  tempLatest.lastUpdate = now;
  tempLatest.valid = true;
  tempConversionPending = false;

  // -----------------------------------------------------------------
  // Broadcast Temperatures via NMEA 0183 XDR Sentence over UDP (10110)
  // -----------------------------------------------------------------
  char bodyBuf[96];
  int pos = snprintf(bodyBuf, sizeof(bodyBuf), "IIXDR");
  bool addedAny = false;

  if (tempLatest.celsius[0] != DEVICE_DISCONNECTED_C) {
    pos += snprintf(bodyBuf + pos, sizeof(bodyBuf) - pos, ",C,%.1f,C,Cabin1", tempLatest.celsius[0]);
    addedAny = true;
  }
  if (tempLatest.celsius[1] != DEVICE_DISCONNECTED_C) {
    pos += snprintf(bodyBuf + pos, sizeof(bodyBuf) - pos, ",C,%.1f,C,Cabin2", tempLatest.celsius[1]);
    addedAny = true;
  }
  if (tempLatest.celsius[2] != DEVICE_DISCONNECTED_C) {
    pos += snprintf(bodyBuf + pos, sizeof(bodyBuf) - pos, ",C,%.1f,C,Outside", tempLatest.celsius[2]);
    addedAny = true;
  }

  if (addedAny) {
    uint8_t cksum = calculateNmeaChecksum(bodyBuf);
    char finalBuf[128];
    snprintf(finalBuf, sizeof(finalBuf), "$%s*%02X\r\n", bodyBuf, cksum);

    udpNmea.beginPacket(IPAddress(255, 255, 255, 255), NMEA_UDP_PORT);
    udpNmea.print(finalBuf);
    udpNmea.endPacket();
  }
}

const char* chargeStateName(uint8_t state) {
  switch (state) {
    case CHARGER_OFF:              return "Off";
    case CHARGER_LOW_POWER:        return "Low power";
    case CHARGER_FAULT:            return "Fault";
    case CHARGER_BULK:             return "Bulk";
    case CHARGER_ABSORPTION:       return "Abs";
    case CHARGER_FLOAT:            return "Float";
    case CHARGER_STORAGE:          return "Storage";
    case CHARGER_EQUALIZE:         return "Equalize";
    case CHARGER_INVERTING:        return "Inverting";
    case CHARGER_POWER_SUPPLY:     return "Power supply";
    case CHARGER_EXTERNAL_CONTROL: return "External control";
    default:                       return "Unknown";
  }
}

void onVictronData(const VictronDevice* dev) {
  if (dev->deviceType == DEVICE_TYPE_SOLAR_CHARGER) {
    if (strcmp(dev->name, "Port Solar") == 0) {
      solarPortLatest.data = dev->solar;
      solarPortLatest.rssi = dev->rssi;
      solarPortLatest.lastUpdate = millis();
      solarPortLatest.valid = true;
      recordSolarCurrentSample(solarPortHistoryTracker, dev->solar.batteryCurrent, solarPortLatest.lastUpdate);
      Serial.printf("[BLE] Port Solar Charger updated | RSSI: %d dBm\n", dev->rssi);
    } else if (strcmp(dev->name, "Starboard Solar") == 0) {
      solarStbdLatest.data = dev->solar;
      solarStbdLatest.rssi = dev->rssi;
      solarStbdLatest.lastUpdate = millis();
      solarStbdLatest.valid = true;
      recordSolarCurrentSample(solarStbdHistoryTracker, dev->solar.batteryCurrent, solarStbdLatest.lastUpdate);
      Serial.printf("[BLE] Starboard Solar Charger updated | RSSI: %d dBm\n", dev->rssi);
    }
  } else if (dev->deviceType == DEVICE_TYPE_BATTERY_MONITOR) {
    shuntLatest.data = dev->battery;
    shuntLatest.rssi = dev->rssi;
    shuntLatest.lastUpdate = millis();
    shuntLatest.valid = true;

    shuntSumCurrent += (float)dev->battery.current;
    shuntSampleCount++;
  }
}

// ---------------------------------------------------------------------
// NVS Helpers & Daily Engine / Solar Yield Integration
// ---------------------------------------------------------------------
void loadSolar30dHistory() {
  prefs.begin("solar30d", true);
  size_t bytes = prefs.getBytesLength("history");
  if (bytes == sizeof(solar30dHistory)) {
    prefs.getBytes("history", solar30dHistory, sizeof(solar30dHistory));
    solar30dCount = SOLAR_30D_SIZE;
  } else if (bytes > 0 && (bytes % sizeof(SolarDailyPoint)) == 0) {
    solar30dCount = (int)(bytes / sizeof(SolarDailyPoint));
    if (solar30dCount > SOLAR_30D_SIZE) solar30dCount = SOLAR_30D_SIZE;
    prefs.getBytes("history", solar30dHistory, solar30dCount * sizeof(SolarDailyPoint));
  } else {
    solar30dCount = 0;
  }
  prefs.end();
}

void saveSolar30dHistory() {
  prefs.begin("solar30d", false);
  prefs.putBytes("history", solar30dHistory, solar30dCount * sizeof(SolarDailyPoint));
  prefs.end();
}

static float portDailyPeakYieldAh = 0.0f;
static float stbdDailyPeakYieldAh = 0.0f;
static float engineDailyYieldAh = 0.0f;
static uint32_t lastEngineSampleMs = 0;

void updateEngineDailyYield(uint32_t nowMs) {
  if (lastEngineSampleMs == 0) {
    lastEngineSampleMs = nowMs;
    return;
  }
  uint32_t elapsedMs = nowMs - lastEngineSampleMs;
  lastEngineSampleMs = nowMs;

  if (elapsedMs > 60000UL) elapsedMs = 60000UL;

  bool anySolar = solarPortLatest.valid || solarStbdLatest.valid;
  if (!shuntLatest.valid || !anySolar) return;

  float solarA = (solarPortLatest.valid ? (float)solarPortLatest.data.batteryCurrent : 0.0f) +
                 (solarStbdLatest.valid ? (float)solarStbdLatest.data.batteryCurrent : 0.0f);
  float battA = (float)shuntLatest.data.current;

  float engineA = (battA > solarA + 0.05f) ? (battA - solarA) : 0.0f;
  engineDailyYieldAh += engineA * ((float)elapsedMs / 3600000.0f);
}

void pollSolar30dHistory() {
  uint32_t nowMs = millis();
  updateEngineDailyYield(nowMs);

  // Use either GPS time or fallback to system time if valid
  time_t nowEpoch = time(nullptr);
  if (nowEpoch < 1700000000) return;

  if (solarPortLatest.valid && solarPortLatest.data.batteryVoltage > 0) {
    float portAh = (float)solarPortLatest.data.yieldToday / solarPortLatest.data.batteryVoltage;
    if (portAh > portDailyPeakYieldAh) portDailyPeakYieldAh = portAh;
  }
  if (solarStbdLatest.valid && solarStbdLatest.data.batteryVoltage > 0) {
    float stbdAh = (float)solarStbdLatest.data.yieldToday / solarStbdLatest.data.batteryVoltage;
    if (stbdAh > stbdDailyPeakYieldAh) stbdDailyPeakYieldAh = stbdAh;
  }

  struct tm localTm;
  localtime_r(&nowEpoch, &localTm);

  uint32_t currentLocalDay = (uint32_t)localTm.tm_mday;

  if (lastEpochDay == 0) {
    lastEpochDay = currentLocalDay;
    return;
  }

  if (currentLocalDay != lastEpochDay) {
    uint32_t localEpochDay = (uint32_t)((nowEpoch - 28800L) / 86400L);

    SolarDailyPoint newPoint = {
      localEpochDay,
      (float)solarMaxCurrentLast10h(solarPortHistoryTracker, nowMs),
      (float)solarMaxCurrentLast10h(solarStbdHistoryTracker, nowMs),
      portDailyPeakYieldAh,
      stbdDailyPeakYieldAh,
      engineDailyYieldAh
    };

    if (solar30dCount < SOLAR_30D_SIZE) {
      solar30dHistory[solar30dCount++] = newPoint;
    } else {
      for (int i = 0; i < SOLAR_30D_SIZE - 1; i++) {
        solar30dHistory[i] = solar30dHistory[i + 1];
      }
      solar30dHistory[SOLAR_30D_SIZE - 1] = newPoint;
    }

    saveSolar30dHistory();
    
    portDailyPeakYieldAh = 0.0f;
    stbdDailyPeakYieldAh = 0.0f;
    engineDailyYieldAh = 0.0f;
    lastEpochDay = currentLocalDay;
  }
}

// ---------------------------------------------------------------------
// Web pages
// ---------------------------------------------------------------------

const char PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Victron Monitor</title>
<style>
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent: #3ddc84; --accent2: #ffb020; --orange: #ffb020; --blue: #5b9dff; --bad: #ff5c5c;
    --border: #24384a; --wire: #2c4055;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 24px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0 0 20px 0; text-align:center; }
  .wrap { max-width: 1000px; margin: 0 auto; }

  .flow-card {
    background: var(--card); border: 1px solid var(--border); border-radius: 16px;
    padding: 20px; margin-bottom: 20px;
  }
  .flow-wrap {
    position: relative; width: 100%; max-width: 720px; margin: 0 auto;
    aspect-ratio: 8 / 3;
  }
  .flow-wrap svg { position: absolute; inset: 0; width: 100%; height: 100%; }
  .flow-line { fill: none; stroke: var(--wire); stroke-width: 3; stroke-linecap: round; }
  .flow-dash {
    fill: none; stroke-width: 3; stroke-linecap: round;
    stroke-dasharray: 8 9; opacity: 0; transition: opacity 0.3s;
    animation-name: flowmove; animation-timing-function: linear; animation-iteration-count: infinite;
    animation-play-state: paused;
  }
  .flow-dash.running { opacity: 1; animation-play-state: running; }
  .flow-dash.reverse { animation-direction: reverse; }
  @keyframes flowmove { to { stroke-dashoffset: -170; } }

  .flow-node {
    position: absolute; transform: translate(-50%, -50%);
    background: var(--bg); border: 1px solid var(--border); border-radius: 12px;
    padding: 10px 14px; text-align: center; min-width: 118px;
    box-shadow: 0 0 0 4px var(--card);
  }
  .flow-node .icon { font-size: 1.4rem; line-height: 1; }
  .flow-node .title { font-size: 0.72rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; margin-top: 2px; }
  .flow-node .amps { font-size: 1.35rem; font-weight: 700; font-variant-numeric: tabular-nums; margin-top: 2px; }
  .flow-node .sub { font-size: 0.75rem; color: var(--muted); margin-top: 1px; font-variant-numeric: tabular-nums; }
  .flow-node.solar .amps { color: var(--accent2); }
  .flow-node.load .amps { color: var(--blue); }
  .flow-node.engine .amps { color: #c084fc; }
  .flow-node.battery.charging .amps { color: var(--accent); }
  .flow-node.battery.discharging .amps { color: var(--bad); }
  .flow-node.battery .dir-arrow { font-size: 0.85rem; margin-right: 2px; }

  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(320px, 1fr)); gap: 18px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 20px 22px; }
  .card h2, .card h1 { margin: 0 0 4px 0; font-size: 1.05rem; display: flex; align-items: center; justify-content: space-between; gap: 8px; }
  .card .header-title { display: flex; align-items: center; gap: 8px; }
  .card a, .card a:visited, .card a:hover, .card a:active { color: inherit; text-decoration: none; }
  .dot { width: 9px; height: 9px; border-radius: 50%; background: var(--muted); display: inline-block; }
  .dot.ok, .dot.green-dot { background: var(--accent); }
  .dot.stale { background: var(--bad); }
  .sub-line { color: var(--muted); font-size: 0.8rem; margin-bottom: 14px; }
  .rows { display: grid; grid-template-columns: 1fr auto; row-gap: 10px; column-gap: 12px; }
  .rows .label { color: var(--muted); font-size: 0.9rem; }
  .rows .value { font-weight: 600; font-size: 1rem; text-align: right; font-variant-numeric: tabular-nums; }
  .value.big { font-size: 1.4rem; color: var(--accent); }
  .value.green { color: var(--accent); }
  .split { display: flex; flex-direction: column; gap: 18px; }
  .split .half { flex: 1 1 0; min-width: 0; }
  .split .half + .half { padding-top: 18px; border-top: 1px solid var(--border); }
  .split .rows { grid-template-columns: 1fr auto; }
  .section-label {
    color: var(--muted); font-size: 0.78rem; margin: 16px 0 10px 0;
    padding-top: 16px; border-top: 1px solid var(--border);
  }
  .sub-header-text { font-size: 0.9rem; font-weight: normal; color: var(--muted); margin-right: 0.6em; }

  .footer { text-align: center; color: var(--muted); font-size: 0.75rem; margin-top: 24px; }
  .footer a { color: var(--muted); text-decoration: underline; }

  .status-bar {
    display: flex; align-items: center; justify-content: center; gap: 18px;
    flex-wrap: wrap; margin: 0 0 18px 0; font-size: 0.85rem;
  }
  .status-pill {
    font-weight: 700; letter-spacing: 0.03em; color: var(--muted);
    padding: 3px 10px; border-radius: 8px; border: 1px solid var(--border);
    display: inline-block;
  }
  .status-pill.ok   { color: var(--accent); border-color: var(--accent); }
  .status-pill.bad   { color: var(--bad); border-color: var(--bad); }
  .status-time { color: var(--muted); font-variant-numeric: tabular-nums; }
</style>
</head>
<body>
<div class="wrap">
  <h1>&#9889; Victron Monitor</h1>

  <div class="status-bar">
    <a href="/nmea" style="color: inherit; text-decoration: none;"><span class="status-pill" id="gps-pill">GPS</span></a>
    <span class="status-pill" id="ais-pill">AIS</span>
    <span class="status-pill" id="hdg-pill">HDG: --°</span>
    <a href="/wind" style="color: inherit; text-decoration: none;"><span class="status-pill" id="wind-speed-pill">WIND: -- kt</span></a>
    <span class="status-pill" id="gps-time-text">--:--:-- --</span>
  </div>

  <div class="flow-card">
    <div class="flow-wrap">
      <svg viewBox="0 0 320 120" preserveAspectRatio="none">
        <path class="flow-line" d="M60,24 L260,24"/>
        <path class="flow-line" d="M60,24 L160,100"/>
        <path class="flow-line" d="M160,100 L260,24"/>
        <path class="flow-line" d="M60,100 L160,100"/>
        <path id="dash-solar" class="flow-dash" d="M60,24 L260,24" style="stroke:#ffb020"/>
        <path id="dash-batt"  class="flow-dash" d="M60,24 L160,100" style="stroke:#3ddc84"/>
        <path id="dash-load"  class="flow-dash" d="M160,100 L260,24" style="stroke:#5b9dff"/>
        <path id="dash-engine" class="flow-dash" d="M60,100 L160,100" style="stroke:#c084fc"/>
      </svg>

      <div class="flow-node solar" style="left:18.75%; top:20%;">
        <div class="icon">&#9728;&#65039;</div>
        <div class="title">Solar</div>
        <div class="amps" id="fd-solar-amps">&mdash;</div>
        <div class="sub" id="fd-solar-sub">&mdash;</div>
      </div>

      <div class="flow-node load" style="left:81.25%; top:20%;">
        <div class="icon">&#9973;</div>
        <div class="title">Loads (est.)</div>
        <div class="amps" id="fd-load-amps">&mdash;</div>
        <div class="sub" id="fd-load-sub">&mdash;</div>
      </div>

      <div class="flow-node engine" style="left:18.75%; top:83.3%;">
        <div class="icon">&#9881;&#65039;</div>
        <div class="title">Engine</div>
        <div class="amps" id="fd-engine-amps">&mdash;</div>
        <div class="sub" id="fd-engine-sub">&mdash;</div>
      </div>

      <div class="flow-node battery" id="fd-batt-node" style="left:50%; top:83.3%;">
        <div class="icon">&#128267;</div>
        <div class="title">Battery</div>
        <div class="amps"><span class="dir-arrow" id="fd-batt-arrow"></span><span id="fd-batt-amps">&mdash;</span></div>
        <div class="sub" id="fd-batt-sub">&mdash;</div>
      </div>
    </div>
  </div>

  <div class="grid">
    <div class="card">
      <h2><span class="header-title"><span class="dot" id="shunt-dot"></span><a href="/shunt">Battery Shunt</a></span></h2>
      <div class="sub-line" id="shunt-age">waiting for data&hellip;</div>
      <div class="rows">
        <div class="label">Voltage</div><div class="value" id="shunt-voltage">&mdash;</div>
        <div class="label">Current</div><div class="value big" id="shunt-current">&mdash;</div>
        <div class="label">State of charge</div><div class="value" id="shunt-soc">&mdash;</div>
        <div class="label">Consumed</div><div class="value green big" id="shunt-consumed">&mdash;</div>
        <div class="label">Starter Battery</div><div class="value" id="shunt-aux">&mdash;</div>
        <div class="label">Alarms</div><div class="value" id="shunt-alarms">&mdash;</div>
      </div>

      <div class="section-label" style="border-top: 1px solid var(--border); padding-top: 16px; margin-top: 16px;">
        <h2 style="margin: 0;">
          <span class="header-title">
            <span class="dot green-dot" id="sun-dot"></span>
            Sunrise / Sunset
          </span>
        </h2>
      </div>

      <div class="rows">
        <div class="label">Civil Dawn</div><div class="value green big" id="sun-dawn">&mdash;</div>
        <div class="label">Sunrise / Sunset</div><div class="value" id="sun-rise-set">&mdash; / &mdash;</div>
        <div class="label">Civil Dusk</div><div class="value green big" id="sun-dusk">&mdash;</div>
      </div>
    </div>
    <div class="card">
      <h2><span class="header-title"><span class="dot" id="solar-dot"></span><a href="/solar">Solar Chargers</a></span><span class="sub-header-text">Port / Stbd</span></h2>
      <div class="sub-line" id="solar-age">waiting for data&hellip;</div>
      <div class="rows">
        <div class="label">Charge state</div><div class="value big" id="solar-state">&mdash; / &mdash;</div>
        <div class="label">Battery voltage (V)</div><div class="value" id="solar-voltage">&mdash; / &mdash;</div>
        <div class="label">Charge current (A)</div><div class="value green big" id="solar-current">&mdash; / &mdash;</div>
        <div class="label">Max current 10h (A)</div><div class="value" id="solar-max-current">&mdash; / &mdash;</div>
        <div class="label"><a href="/solar-yield">Yield today (Ah)</a></div><div class="value" id="solar-yield">&mdash; / &mdash;</div>
      </div>

      <div class="section-label" style="border-top: 1px solid var(--border); padding-top: 16px; margin-top: 16px;">
      <h1 style="color: var(--text);"><span class="header-title"><span class="dot" id="temps-dot"></span><a href="/temps">Temperatures</a></span></h1>
      </div>
      <div class="rows">
        <div class="label">Cabin1</div><div class="value green big" id="temp-cabin1">&mdash;</div>
        <div class="label">Cabin2</div><div class="value green big" id="temp-cabin2">&mdash;</div>
        <div class="label">Outside</div><div class="value green big" id="temp-outside">&mdash;</div>
      </div>
    </div>
    <div class="card">
      <div class="split">
        <div class="half">
          <h2><span class="header-title"><span class="dot" id="heater-dot"></span><a href="http://192.168.8.65/">Diesel Heater</a></span></h2>
          <div class="sub-line" id="heater-age">waiting for data&hellip;</div>
          <div class="rows">
            <div class="label">Burn rate</div><div class="value green big" id="heater-rate">&mdash;</div>
            <div class="label">Used today</div><div class="value" id="heater-today">&mdash;</div>
            <div class="label">Lifetime used</div><div class="value" id="heater-total">&mdash;</div>
            <div class="label">Tank level (1h max)</div><div class="value" id="heater-tank-pct">&mdash;</div>
          </div>
        </div>
        <div class="half">
          <h2><span class="header-title"><span class="dot" id="tides-dot"></span><a href="/tides">Tides</a></span></h2>
          <div class="sub-line" id="tides-station">waiting for GPS fix&hellip;</div>
          <div class="rows">
            <div class="label">Current / Trend</div><div class="value big" id="tides-current">&mdash;</div>
            <div class="label">Next High</div><div class="value" id="tides-next-high">&mdash;</div>
            <div class="label">Next Low</div><div class="value" id="tides-next-low">&mdash;</div>
          </div>
        </div>
      </div>
    </div>
  </div>

  <div class="footer">Auto-refreshing every 2s &middot; 192.168.8.66 &middot; <span id="sys-stats">uptime &mdash;</span> &middot; <a href="/update">OTA Update</a></div>
</div>

<script>
function ageStr(ms) {
  if (ms == null) return "no data yet";
  const s = Math.round(ms / 1000);
  if (s < 5) return "updated just now";
  if (s < 60) return "updated " + s + "s ago";
  return "updated " + Math.round(s / 60) + "m ago";
}
function setDot(id, valid, ageMs, maxAgeMs = 15000) {
  const el = document.getElementById(id);
  el.className = "dot " + (!valid ? "" : (ageMs < maxAgeMs ? "ok" : "stale"));
}

function setPill(id, valid, ageMs, maxAgeMs = 15000) {
  const el = document.getElementById(id);
  const connected = valid && ageMs < maxAgeMs;
  el.className = "status-pill " + (connected ? "ok" : "bad");
}

function speedFor(amps) {
  const mag = Math.max(Math.abs(amps), 0.05);
  return Math.max(3.6, Math.min(18, 20 / mag));
}

function setFlow(el, active, amps, reverse) {
  el.classList.toggle("running", active);
  el.classList.toggle("reverse", !!reverse);
  if (active) el.style.animationDuration = speedFor(amps) + "s";
}

async function refresh() {
  try {
    const res = await fetch("/data");
    const d = await res.json();
    const THRESH = 0.05;

    setDot("shunt-dot", d.shunt.valid, d.shunt.ageMs);
    document.getElementById("shunt-age").textContent = ageStr(d.shunt.valid ? d.shunt.ageMs : null);
    if (d.shunt.valid) {
      const voltageEl = document.getElementById("shunt-voltage");
      const voltageV = d.shunt.voltage;
      voltageEl.textContent = voltageV.toFixed(2) + " V";

      if (voltageV < 12.9) {
        voltageEl.style.color = "var(--bad)";
      } else if (voltageV < 13.0) {
        voltageEl.style.color = "var(--accent2)";
      } else {
        voltageEl.style.color = "var(--text)";
      }
      const currentEl = document.getElementById("shunt-current");
      const currentA = d.shunt.current;
      currentEl.textContent = currentA.toFixed(2) + " A";

      if (currentA < -THRESH) {
        currentEl.style.color = "var(--bad)";
      } else if (currentA > THRESH) {
        currentEl.style.color = "var(--accent)";
      } else {
        currentEl.style.color = "var(--text)";
      }
      document.getElementById("shunt-soc").textContent = d.shunt.soc.toFixed(1) + " %";
      
      const consumedEl = document.getElementById("shunt-consumed");
      const ah = d.shunt.consumedAh;
      consumedEl.textContent = ah.toFixed(1) + " Ah";

      if (ah <= -350) {
        consumedEl.style.color = "var(--bad)";
      } else if (ah <= -300) {
        consumedEl.style.color = "var(--orange)";
      } else if (ah <= -200) {
        consumedEl.style.color = "var(--accent2)";
      } else {
        consumedEl.style.color = "var(--accent)";
      }

      document.getElementById("shunt-aux").textContent = d.shunt.auxVoltage.toFixed(2) + " V";
      const alarms = [];
      if (d.shunt.alarmLowVoltage) alarms.push("Low V");
      if (d.shunt.alarmHighVoltage) alarms.push("High V");
      if (d.shunt.alarmLowSOC) alarms.push("Low SOC");
      if (d.shunt.alarmLowTemperature) alarms.push("Low temp");
      if (d.shunt.alarmHighTemperature) alarms.push("High temp");
      document.getElementById("shunt-alarms").textContent = alarms.length ? alarms.join(", ") : "none";
    }

    if (d.sun && d.sun.valid) {
      document.getElementById("sun-dawn").textContent = d.sun.dawn;
      document.getElementById("sun-rise-set").textContent = d.sun.rise + " / " + d.sun.set;
      document.getElementById("sun-dusk").textContent = d.sun.dusk;
    } else {
      document.getElementById("sun-dawn").textContent = "No GPS fix";
      document.getElementById("sun-rise-set").textContent = "— / —";
      document.getElementById("sun-dusk").textContent = "No GPS fix";
    }

    setPill("gps-pill", d.gps.valid, d.gps.ageMs);
    setPill("ais-pill", d.ais.valid, d.ais.ageMs, 60000);

    const hdgPill = document.getElementById("hdg-pill");
    const hdgValid = d.heading && d.heading.valid && d.heading.ageMs < 60000;
    setPill("hdg-pill", d.heading && d.heading.valid, d.heading ? d.heading.ageMs : null, 60000);
    hdgPill.textContent = hdgValid ? `HDG: ${d.heading.deg.toFixed(0)}°` : "HDG: --°";
    
    const windPill = document.getElementById("wind-speed-pill");
    const windValid = d.wind.valid && d.wind.ageMs < 30000;
    windPill.className = "status-pill " + (windValid ? "ok" : "bad");
    windPill.textContent = windValid ? `WIND: ${d.wind.speed.toFixed(1)} kt` : "WIND: -- kt";

    const timeValid = d.timeInfo.valid && d.timeInfo.ageMs < 15000;
    setPill("gps-time-text", d.timeInfo.valid, d.timeInfo.ageMs);
    document.getElementById("gps-time-text").textContent = timeValid
      ? d.timeInfo.text
      : "NO TIME SYNC";

    const portOk = d.solarPort && d.solarPort.valid;
    const stbdOk = d.solarStbd && d.solarStbd.valid;
    const solarValid = portOk || stbdOk;
    const minSolarAge = Math.min(portOk ? d.solarPort.ageMs : Infinity, stbdOk ? d.solarStbd.ageMs : Infinity);

    setDot("solar-dot", solarValid, minSolarAge);
    document.getElementById("solar-age").textContent = ageStr(solarValid ? minSolarAge : null);

    const portState = portOk ? d.solarPort.chargeState : "—";
    const stbdState = stbdOk ? d.solarStbd.chargeState : "—";
    document.getElementById("solar-state").textContent = portState + " / " + stbdState;

    const portVolts = portOk ? d.solarPort.batteryVoltage.toFixed(2) : "—";
    const stbdVolts = stbdOk ? d.solarStbd.batteryVoltage.toFixed(2) : "—";
    document.getElementById("solar-voltage").textContent = portVolts + " / " + stbdVolts;

    const portCurr = portOk ? d.solarPort.batteryCurrent : 0;
    const stbdCurr = stbdOk ? d.solarStbd.batteryCurrent : 0;
    const portCurrStr = portOk ? portCurr.toFixed(2) : "—";
    const stbdCurrStr = stbdOk ? stbdCurr.toFixed(2) : "—";
    document.getElementById("solar-current").textContent = portCurrStr + " / " + stbdCurrStr;

    const portMax = portOk ? d.solarPort.maxCurrent10h.toFixed(2) : "—";
    const stbdMax = stbdOk ? d.solarStbd.maxCurrent10h.toFixed(2) : "—";
    document.getElementById("solar-max-current").textContent = portMax + " / " + stbdMax;

    const portYieldAh = (portOk && d.solarPort.batteryVoltage > 0) ? (d.solarPort.yieldToday / d.solarPort.batteryVoltage) : 0;
    const stbdYieldAh = (stbdOk && d.solarStbd.batteryVoltage > 0) ? (d.solarStbd.yieldToday / d.solarStbd.batteryVoltage) : 0;
    const portYieldStr = portOk ? portYieldAh.toFixed(1) : "—";
    const stbdYieldStr = stbdOk ? stbdYieldAh.toFixed(1) : "—";
    document.getElementById("solar-yield").textContent = portYieldStr + " / " + stbdYieldStr;

    setDot("temps-dot", d.temps.valid, d.temps.ageMs);
    const tempEls = { cabin1: "temp-cabin1", cabin2: "temp-cabin2", outside: "temp-outside" };
    const tempVals = { cabin1: d.temps.cabin1C, cabin2: d.temps.cabin2C, outside: d.temps.outsideC };
    for (const key in tempEls) {
      const el = document.getElementById(tempEls[key]);
      const v = tempVals[key];
      el.textContent = (v === null) ? "no probe" : v.toFixed(1) + " \u00b0C";
    }

    setDot("heater-dot", d.heater.valid, d.heater.ageMs);
    document.getElementById("heater-age").textContent = ageStr(d.heater.valid ? d.heater.ageMs : null);
    if (d.heater.valid) {
      document.getElementById("heater-rate").textContent = d.heater.rateLph.toFixed(2) + " L/hr";
      document.getElementById("heater-today").textContent = d.heater.todayLiters.toFixed(3) + " L";
      document.getElementById("heater-total").textContent = d.heater.totalLiters.toFixed(3) + " L";

      const tankPctEl = document.getElementById("heater-tank-pct");
      if (!d.heater.tankValid || d.heater.tankMaxPct1h === null) {
        tankPctEl.textContent = "no data";
      } else {
        const staleTag = d.heater.tankStale ? " (last live reading stale)" : "";
        tankPctEl.textContent = d.heater.tankMaxPct1h.toFixed(0) + " %" + staleTag;
      }
    }

    if (d.tides) {
      setDot("tides-dot", d.tides.valid, d.tides.ageMs, 3600000);
      if (d.tides.valid) {
        document.getElementById("tides-station").textContent = d.tides.station + " (" + d.tides.distKm.toFixed(1) + " km)";
        const curEl = document.getElementById("tides-current");
        const arrow = d.tides.trend === "Rising" ? "\u25b2 " : (d.tides.trend === "Falling" ? "\u25bc " : "");
        curEl.textContent = arrow + (d.tides.heightM * 3.28084).toFixed(1) + " ft · " + d.tides.trend;
        curEl.style.color = d.tides.trend === "Rising" ? "var(--accent)" : (d.tides.trend === "Falling" ? "var(--blue)" : "var(--text)");
        document.getElementById("tides-next-high").textContent = d.tides.nextHigh;
        document.getElementById("tides-next-low").textContent = d.tides.nextLow;
      } else {
        document.getElementById("tides-station").textContent = d.gps.valid ? "fetching CHS station…" : "waiting for GPS fix…";
        document.getElementById("tides-current").textContent = "—";
        document.getElementById("tides-next-high").textContent = "—";
        document.getElementById("tides-next-low").textContent = "—";
      }
    }

    const solarOk = solarValid, battOk = d.shunt.valid;
    const solarA = portCurr + stbdCurr;
    const portW = portOk ? d.solarPort.panelPower : 0;
    const stbdW = stbdOk ? d.solarStbd.panelPower : 0;
    const solarW = portW + stbdW;

    const battA  = battOk ? d.shunt.current : 0;
    const voltage = battOk ? d.shunt.voltage : (portOk ? d.solarPort.batteryVoltage : (stbdOk ? d.solarStbd.batteryVoltage : 0));
    const loadA = (solarOk && battOk) ? Math.max(0, solarA - battA) : null;

    document.getElementById("fd-solar-amps").textContent = solarOk ? solarA.toFixed(2) + " A" : "—";
    document.getElementById("fd-solar-sub").textContent = solarOk ? solarW.toFixed(0) + " W" : "no data";
    setFlow(document.getElementById("dash-solar"), solarOk && solarA > THRESH, solarA, false);

    document.getElementById("fd-load-amps").textContent = loadA !== null ? loadA.toFixed(2) + " A" : "—";
    document.getElementById("fd-load-sub").textContent = loadA !== null ? (loadA * voltage).toFixed(0) + " W (calc.)" : "need both devices";
    const battToLoadA = (battOk && battA < -THRESH) ? -battA : 0;
    setFlow(document.getElementById("dash-load"), battToLoadA > THRESH, battToLoadA, false);

    const engineOk = solarOk && battOk;
    const engineA = (engineOk && battA > solarA) ? (battA - solarA) : 0;
    document.getElementById("fd-engine-amps").textContent = engineOk ? engineA.toFixed(2) + " A" : "—";
    document.getElementById("fd-engine-sub").textContent = engineOk ? (engineA * voltage).toFixed(0) + " W (calc.)" : "need both devices";
    setFlow(document.getElementById("dash-engine"), engineOk && engineA > THRESH, engineA, false);

    const battNode = document.getElementById("fd-batt-node");
    const battArrow = document.getElementById("fd-batt-arrow");
    battNode.classList.remove("charging", "discharging");
    if (battOk) {
      document.getElementById("fd-batt-amps").textContent = Math.abs(battA).toFixed(2) + " A";
      document.getElementById("fd-batt-sub").textContent = d.shunt.voltage.toFixed(2) + " V \u00b7 " + d.shunt.soc.toFixed(0) + "%";
      if (battA > THRESH) {
        battNode.classList.add("charging"); battArrow.textContent = "\u25b2";
      } else if (battA < -THRESH) {
        battNode.classList.add("discharging"); battArrow.textContent = "\u25bc";
      } else {
        battArrow.textContent = "";
      }
    } else {
      document.getElementById("fd-batt-amps").textContent = "—";
      document.getElementById("fd-batt-sub").textContent = "no data";
      battArrow.textContent = "";
    }
    setFlow(document.getElementById("dash-batt"), battOk && battA > THRESH, battA, false);

    if (d.system) {
      const uptimeH = (d.system.uptimeSec / 3600).toFixed(1);
      document.getElementById("sys-stats").textContent = `uptime ${uptimeH}h`;
    }

  } catch (e) {
    console.error(e);
  }
}
refresh();
setInterval(refresh, 2000);
</script>
</body>
</html>
)HTML";

// ---------------------------------------------------------------------
// OTA Web Update Page & Setup
// ---------------------------------------------------------------------
const char OTA_PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Firmware OTA Update</title>
<style>
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent: #3ddc84; --bad: #ff5c5c; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 24px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  .wrap { max-width: 600px; margin: 0 auto; }
  .header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 20px; }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0; }
  .back-btn {
    color: var(--muted); text-decoration: none; font-size: 0.9rem;
    padding: 6px 12px; border: 1px solid var(--border); border-radius: 8px; background: var(--card);
  }
  .back-btn:hover { color: var(--text); }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 22px; }
  input[type=file] { width: 100%; margin: 14px 0; color: var(--muted); }
  button {
    background: var(--accent); color: #09130d; border: 0; border-radius: 8px;
    padding: 10px 18px; font-weight: 700; cursor: pointer;
  }
  #status { margin-top: 14px; font-size: 0.9rem; color: var(--muted); }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <h1>OTA Firmware Update</h1>
    <a href="/" class="back-btn">&larr; Dashboard</a>
  </div>
  <div class="card">
    <p style="margin-top:0; color:var(--muted); font-size:0.9rem;">
      Select a compiled <code>firmware.bin</code> file for ESP32-S3.
    </p>
    <form id="otaForm" method="POST" action="/update" enctype="multipart/form-data">
      <input type="file" name="firmware" accept=".bin" required>
      <button type="submit">Upload &amp; Reboot</button>
    </form>
    <div id="status"></div>
  </div>
</div>
<script>
document.getElementById("otaForm").addEventListener("submit", function(e) {
  e.preventDefault();
  const fileInput = this.querySelector('input[type="file"]');
  if (!fileInput.files.length) return;
  const statusEl = document.getElementById("status");
  statusEl.textContent = "Uploading firmware...";

  const xhr = new XMLHttpRequest();
  xhr.open("POST", "/update", true);
  xhr.upload.onprogress = function(ev) {
    if (ev.lengthComputable) {
      const pct = Math.round((ev.loaded / ev.total) * 100);
      statusEl.textContent = "Uploading: " + pct + "%";
    }
  };
  xhr.onload = function() {
    if (xhr.status === 200) {
      statusEl.textContent = "Update complete! Rebooting device...";
      setTimeout(() => { window.location.href = "/"; }, 6000);
    } else {
      statusEl.textContent = "Update failed (" + xhr.status + "): " + xhr.responseText;
    }
  };
  xhr.onerror = function() {
    statusEl.textContent = "Network error during upload.";
  };
  const fd = new FormData();
  fd.append("firmware", fileInput.files[0]);
  xhr.send(fd);
});
</script>
</body>
</html>
)HTML";

void setupOTA() {
  ArduinoOTA.setHostname(DEVICE_HOSTNAME);
  // Optional: set a password in secrets.h, e.g. #define OTA_PASSWORD "changeme"
  #ifdef OTA_PASSWORD
  ArduinoOTA.setPassword(OTA_PASSWORD);
  #endif

  ArduinoOTA.onStart([]() {
    otaInProgress = true;
    String type = (ArduinoOTA.getCommand() == U_FLASH) ? "firmware" : "filesystem";
    Serial.println("[OTA] Start updating " + type);
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    esp_task_wdt_reset();
    static uint8_t lastPct = 101;
    uint8_t pct = (total > 0) ? (progress * 100U) / total : 0;
    if (pct != lastPct && pct % 10 == 0) {
      lastPct = pct;
      Serial.printf("[OTA] Progress: %u%%\n", pct);
    }
  });

  ArduinoOTA.onEnd([]() {
    otaInProgress = false;
    Serial.println("\n[OTA] Complete, rebooting...");
  });

  ArduinoOTA.onError([](ota_error_t error) {
    otaInProgress = false;
    Serial.printf("[OTA] Error[%u]\n", error);
  });

  ArduinoOTA.begin();
  Serial.println("[OTA] ArduinoOTA ready.");

  server.on("/update", HTTP_GET, []() {
    server.sendHeader("Connection", "close");
    server.send_P(200, "text/html", OTA_PAGE_HTML);
  });

  server.on(
    "/update", HTTP_POST,
    []() {
      bool ok = !Update.hasError();
      otaInProgress = false;
      server.sendHeader("Connection", "close");
      server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : Update.errorString());
      if (ok) {
        delay(300);
        ESP.restart();
      }
    },
    []() {
      HTTPUpload& upload = server.upload();
      if (upload.status == UPLOAD_FILE_START) {
        otaInProgress = true;
        esp_task_wdt_reset();
        Serial.printf("[OTA] Web upload start: %s\n", upload.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
          Update.printError(Serial);
        }
      } else if (upload.status == UPLOAD_FILE_WRITE) {
        esp_task_wdt_reset();
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
          Update.printError(Serial);
        }
      } else if (upload.status == UPLOAD_FILE_END) {
        esp_task_wdt_reset();
        if (Update.end(true)) {
          Serial.printf("[OTA] Web upload success: %u bytes\n", upload.totalSize);
        } else {
          Update.printError(Serial);
        }
      } else if (upload.status == UPLOAD_FILE_ABORTED) {
        otaInProgress = false;
        Update.end();
        Serial.println("[OTA] Web upload aborted");
      }
    }
  );
}

// ---------------------------------------------------------------------
// Plotted Tide Curve Web Page & JSON Endpoint
// ---------------------------------------------------------------------
char tideCurveBuf[8192];

void handleTideHistory() {
  time_t nowEpoch = time(nullptr);
  int pos = 0;
  pos += snprintf(tideCurveBuf + pos, sizeof(tideCurveBuf) - pos,
                  "{\"station\":\"%s\",\"distKm\":%.1f,\"now\":%lu,\"status\":\"%s\",\"reset\":\"%s\",\"curve\":[",
                  tideData.stationName,
                  tideData.stationDistKm,
                  (unsigned long)(nowEpoch > 1700000000 ? nowEpoch : 0),
                  tideStatus,
                  resetReasonName());

  for (int i = 0; i < tideData.curveCount; i++) {
    if (pos >= (int)sizeof(tideCurveBuf) - 96) break;
    pos += snprintf(tideCurveBuf + pos, sizeof(tideCurveBuf) - pos,
                     "%s{\"t\":%u,\"h\":%.2f}",
                     (i > 0) ? "," : "",
                     tideData.curve[i].timestamp,
                     tideData.curve[i].heightM);
  }

  pos += snprintf(tideCurveBuf + pos, sizeof(tideCurveBuf) - pos, "],\"events\":[");
  for (int i = 0; i < tideData.eventCount; i++) {
    if (pos >= (int)sizeof(tideCurveBuf) - 96) break;
    pos += snprintf(tideCurveBuf + pos, sizeof(tideCurveBuf) - pos,
                     "%s{\"t\":%u,\"h\":%.2f,\"type\":\"%s\"}",
                     (i > 0) ? "," : "",
                     tideData.events[i].timestamp,
                     tideData.events[i].heightM,
                     tideData.events[i].isHigh ? "High" : "Low");
  }
  pos += snprintf(tideCurveBuf + pos, sizeof(tideCurveBuf) - pos, "]}");

  server.sendHeader("Connection", "close");
  server.send(200, "application/json", tideCurveBuf);
}

const char TIDES_PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Tide Curve</title>
<script src="https://cdn.jsdelivr.net/npm/chart.js@4"></script>
<style>
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent: #3ddc84; --blue: #5b9dff; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 24px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  .wrap { max-width: 900px; margin: 0 auto; }
  .header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 20px; }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0; }
  .sub { color: var(--muted); font-size: 0.85rem; margin-top: 4px; }
  .back-btn {
    color: var(--muted); text-decoration: none; font-size: 0.9rem;
    padding: 6px 12px; border: 1px solid var(--border); border-radius: 8px; background: var(--card);
  }
  .back-btn:hover { color: var(--text); }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 20px; margin-bottom: 18px; }
  .events-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr)); gap: 12px; }
  .event-pill {
    background: var(--bg); border: 1px solid var(--border); border-radius: 10px;
    padding: 10px 14px; display: flex; justify-content: space-between; align-items: center;
  }
  .event-type { font-size: 0.8rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; }
  .event-val { font-weight: 700; font-size: 1rem; font-variant-numeric: tabular-nums; }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <div>
      <h1 id="page-title">Tide Curve (CHS)</h1>
      <div class="sub" id="station-sub">Loading station data…</div>
    </div>
    <a href="/" class="back-btn">&larr; Dashboard</a>
  </div>
  <div class="card">
    <canvas id="tideChart" height="120"></canvas>
  </div>
  <div class="card">
    <div class="events-grid" id="events-list"></div>
  </div>
</div>

<script>
let tideChart;
const M_TO_FT = 3.28084; // CHS data is in metres; display in feet
function fmtTime(ts) {
  const d = new Date(ts * 1000);
  return d.toLocaleTimeString([], {hour:'2-digit', minute:'2-digit'});
}

// Custom plugin to draw vertical "Now" line
const nowLinePlugin = {
  id: 'nowLine',
  afterDatasetsDraw(chart) {
    const idx = chart.options.plugins.nowLine?.nowIndex;
    if (idx == null || idx < 0) return;
    const meta = chart.getDatasetMeta(0);
    if (!meta || !meta.data[idx]) return;
    const x = meta.data[idx].x;
    const { top, bottom } = chart.chartArea;
    const ctx = chart.ctx;
    ctx.save();
    ctx.beginPath();
    ctx.setLineDash([5, 5]);
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#3ddc84';
    ctx.moveTo(x, top);
    ctx.lineTo(x, bottom);
    ctx.stroke();
    ctx.fillStyle = '#3ddc84';
    ctx.font = '600 11px sans-serif';
    ctx.fillText('NOW', x + 5, top + 14);
    ctx.restore();
  }
};

async function loadTides() {
  try {
    const r = await fetch('/tide-history');
    const data = await r.json();
    if (!data.curve || data.curve.length === 0) {
      document.getElementById('station-sub').textContent =
        'Waiting: ' + (data.status || 'no status') + '  [last reset: ' + (data.reset || '?') + ']';
      return;
    }

    document.getElementById('station-sub').textContent =
      `Station: ${data.station} (${data.distKm.toFixed(1)} km away) · Heights in feet (Chart Datum)`;

    const labels = data.curve.map(p => fmtTime(p.t));
    const heights = data.curve.map(p => p.h * M_TO_FT);

    // Find closest index to current time
    let nowIdx = -1;
    let bestDiff = Infinity;
    if (data.now > 0) {
      data.curve.forEach((p, idx) => {
        const diff = Math.abs(p.t - data.now);
        if (diff < bestDiff) { bestDiff = diff; nowIdx = idx; }
      });
    }

    // Render upcoming high/low pills
    const evContainer = document.getElementById('events-list');
    evContainer.innerHTML = '';
    (data.events || []).forEach(ev => {
      if (data.now > 0 && ev.t < data.now - 1800) return;
      const div = document.createElement('div');
      div.className = 'event-pill';
      div.innerHTML = `
        <div>
          <div class="event-type">${ev.type} Tide</div>
          <div style="font-size:0.85rem; color:var(--text); margin-top:2px;">${fmtTime(ev.t)}</div>
        </div>
        <div class="event-val" style="color:${ev.type === 'High' ? 'var(--accent)' : 'var(--blue)'}">
          ${(ev.h * M_TO_FT).toFixed(1)} ft
        </div>
      `;
      evContainer.appendChild(div);
    });

    if (!tideChart) {
      tideChart = new Chart(document.getElementById('tideChart'), {
        type: 'line',
        plugins: [nowLinePlugin],
        data: {
          labels,
          datasets: [{
            label: 'Tide Height (ft)',
            data: heights,
            borderColor: '#5b9dff',
            backgroundColor: 'rgba(91, 157, 255, 0.15)',
            fill: true,
            tension: 0.4,
            pointRadius: 0
          }]
        },
        options: {
          responsive: true,
          scales: {
            x: { ticks: { color: '#8ea0b3', maxTicksLimit: 12 } },
            y: { ticks: { color: '#8ea0b3' } }
          },
          plugins: {
            legend: { labels: { color: '#e8eef4' } },
            nowLine: { nowIndex: nowIdx }
          }
        }
      });
    } else {
      tideChart.data.labels = labels;
      tideChart.data.datasets[0].data = heights;
      tideChart.options.plugins.nowLine.nowIndex = nowIdx;
      tideChart.update();
    }
  } catch (e) {
    console.error(e);
  }
}
loadTides();
setInterval(loadTides, 60000);
</script>
</body>
</html>
)HTML";

void handleTidesPage() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", TIDES_PAGE_HTML);
}

// ---------------------------------------------------------------------
// NMEA 0183 UDP Gateway Web Page
// ---------------------------------------------------------------------
const char NMEA_PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>NMEA 0183 UDP Gateway</title>
<style>
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent: #3ddc84; --bad: #ff5c5c; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 24px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  .wrap { max-width: 900px; margin: 0 auto; }
  .header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 20px; }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0; }
  .back-btn {
    color: var(--muted); text-decoration: none; font-size: 0.9rem;
    padding: 6px 12px; border: 1px solid var(--border); border-radius: 8px; background: var(--card);
  }
  .back-btn:hover { color: var(--text); }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 20px; margin-bottom: 20px; }
  .card h2 { margin: 0 0 12px 0; font-size: 1.05rem; display: flex; align-items: center; justify-content: space-between; }
  .dot { width: 9px; height: 9px; border-radius: 50%; background: var(--muted); display: inline-block; }
  .dot.ok { background: var(--accent); }
  .dot.stale { background: var(--bad); }
  .rows { display: grid; grid-template-columns: 1fr auto; row-gap: 10px; column-gap: 12px; }
  .rows .label { color: var(--muted); font-size: 0.9rem; }
  .rows .value { font-weight: 600; font-size: 1rem; text-align: right; font-variant-numeric: tabular-nums; }
  .msg-box {
    margin-top: 14px; background: var(--bg); border: 1px solid var(--border); border-radius: 8px;
    padding: 10px; font-family: monospace; font-size: 0.85rem; word-break: break-all; color: var(--accent);
  }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <h1>NMEA 0183 UDP Gateway (Port 10110)</h1>
    <a href="/" class="back-btn">&larr; Dashboard</a>
  </div>
  
  <div class="card">
    <h2><span><span class="dot" id="gps-dot"></span> GPS (4800 Baud)</span><span id="gps-age" style="font-size:0.8rem; color:var(--muted);">--</span></h2>
    <div class="rows">
      <div class="label">Status</div><div class="value" id="gps-status">Waiting...</div>
      <div class="label">Total Messages</div><div class="value" id="gps-count">0</div>
    </div>
    <div class="msg-box" id="gps-last">No messages received yet.</div>
  </div>

  <div class="card">
    <h2><span><span class="dot" id="wind-dot"></span> Anemometer (4800 Baud)</span><span id="wind-age" style="font-size:0.8rem; color:var(--muted);">--</span></h2>
    <div class="rows">
      <div class="label">Status</div><div class="value" id="wind-status">Waiting...</div>
      <div class="label">Wind Angle / Speed</div><div class="value" id="wind-reading">--</div>
      <div class="label">Total Messages</div><div class="value" id="wind-count">0</div>
    </div>
    <div class="msg-box" id="wind-last">No messages received yet.</div>
  </div>

  <div class="card">
    <h2><span><span class="dot" id="ais-dot"></span> AIS (38400 Baud)</span><span id="ais-age" style="font-size:0.8rem; color:var(--muted);">--</span></h2>
    <div class="rows">
      <div class="label">Status</div><div class="value" id="ais-status">Waiting...</div>
      <div class="label">Total Messages</div><div class="value" id="ais-count">0</div>
    </div>
    <div class="msg-box" id="ais-last">No messages received yet.</div>
  </div>
</div>

<script>
function ageStr(ms) {
  if (ms == null) return "no data";
  const s = Math.round(ms / 1000);
  if (s < 5) return "just now";
  if (s < 60) return s + "s ago";
  return Math.round(s / 60) + "m ago";
}

async function refreshNmea() {
  try {
    const res = await fetch("/data");
    const d = await res.json();

    const gpsOk = d.gps.valid && d.gps.ageMs < 15000;
    document.getElementById("gps-dot").className = "dot " + (!d.gps.valid ? "" : (gpsOk ? "ok" : "stale"));
    document.getElementById("gps-status").textContent = gpsOk ? "Active" : (d.gps.valid ? "Stale" : "No Signal");
    document.getElementById("gps-age").textContent = ageStr(d.gps.valid ? d.gps.ageMs : null);
    document.getElementById("gps-count").textContent = d.gps.msgCount || 0;
    document.getElementById("gps-last").textContent = d.gps.lastMsg || "No messages received yet.";

    const windOk = d.wind.valid && d.wind.ageMs < 15000;
    document.getElementById("wind-dot").className = "dot " + (!d.wind.valid ? "" : (windOk ? "ok" : "stale"));
    document.getElementById("wind-status").textContent = windOk ? "Active" : (d.wind.valid ? "Stale" : "No Signal");
    document.getElementById("wind-age").textContent = ageStr(d.wind.valid ? d.wind.ageMs : null);
    document.getElementById("wind-reading").textContent = d.wind.valid ? `${d.wind.angle.toFixed(1)}° (${d.wind.speed.toFixed(1)} ${d.wind.units})` : "No data";
    document.getElementById("wind-count").textContent = d.wind.msgCount || 0;
    document.getElementById("wind-last").textContent = d.wind.lastMsg || "No messages received yet.";

    const aisOk = d.ais.valid && d.ais.ageMs < 60000;
    document.getElementById("ais-dot").className = "dot " + (!d.ais.valid ? "" : (aisOk ? "ok" : "stale"));
    document.getElementById("ais-status").textContent = aisOk ? "Active" : (d.ais.valid ? "Stale" : "No Signal");
    document.getElementById("ais-age").textContent = ageStr(d.ais.valid ? d.ais.ageMs : null);
    document.getElementById("ais-count").textContent = d.ais.msgCount || 0;
    document.getElementById("ais-last").textContent = d.ais.lastMsg || "No messages received yet.";
  } catch (e) {
    console.error(e);
  }
}
refreshNmea();
setInterval(refreshNmea, 2000);
</script>
</body>
</html>
)HTML";

void handleNmeaPage() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", NMEA_PAGE_HTML);
}

// ---------------------------------------------------------------------
// Common Time Helper
// ---------------------------------------------------------------------
uint32_t currentTimestamp() {
  time_t t = time(nullptr);
  if (t > 1700000000L) return (uint32_t)t;
  return millis() / 1000;
}

// ---------------------------------------------------------------------
// Rolling 24-hour Solar Charge Current History (Port & Starboard)
// ---------------------------------------------------------------------
void pollSolarHistory() {
  if (!solarPortLatest.valid && !solarStbdLatest.valid) return;
  uint32_t now = millis();
  if (lastSolar24hSampleAt != 0 && now - lastSolar24hSampleAt < SOLAR_24H_INTERVAL_MS) return;
  lastSolar24hSampleAt = now;

  float portCurrent = solarPortLatest.valid ? (float)solarPortLatest.data.batteryCurrent : 0.0f;
  float stbdCurrent = solarStbdLatest.valid ? (float)solarStbdLatest.data.batteryCurrent : 0.0f;

  solar24hHistory[solar24hHead] = { currentTimestamp(), portCurrent, stbdCurrent };
  solar24hHead = (solar24hHead + 1) % SOLAR_24H_SIZE;
  if (solar24hCount < SOLAR_24H_SIZE) solar24hCount++;
}

char solarHistoryBuf[8192];

void handleSolarHistory() {
  int pos = 0;
  pos += snprintf(solarHistoryBuf + pos, sizeof(solarHistoryBuf) - pos, "[");
  int start = (solar24hHead - solar24hCount + SOLAR_24H_SIZE) % SOLAR_24H_SIZE;
  for (int i = 0; i < solar24hCount; i++) {
    if (pos >= (int)sizeof(solarHistoryBuf) - 64) break;
    int idx = (start + i) % SOLAR_24H_SIZE;
    pos += snprintf(solarHistoryBuf + pos, sizeof(solarHistoryBuf) - pos,
                     "%s{\"t\":%u,\"p\":%.2f,\"s\":%.2f}",
                     (i > 0) ? "," : "",
                     solar24hHistory[idx].timestamp,
                     solar24hHistory[idx].portCurrent,
                     solar24hHistory[idx].stbdCurrent);
  }
  pos += snprintf(solarHistoryBuf + pos, sizeof(solarHistoryBuf) - pos, "]");
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", solarHistoryBuf);
}

const char SOLAR_PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Solar History (24h)</title>
<script src="https://cdn.jsdelivr.net/npm/chart.js@4"></script>
<style>
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent2: #ffb020; --blue: #5b9dff; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 24px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  .wrap { max-width: 900px; margin: 0 auto; }
  .header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 20px; }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0; }
  .back-btn {
    color: var(--muted); text-decoration: none; font-size: 0.9rem;
    padding: 6px 12px; border: 1px solid var(--border); border-radius: 8px; background: var(--card);
  }
  .back-btn:hover { color: var(--text); }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 20px; }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <h1>Solar Charge Current (Last 24 Hours)</h1>
    <a href="/" class="back-btn">&larr; Dashboard</a>
  </div>
  <div class="card">
    <canvas id="solarChart" height="120"></canvas>
  </div>
</div>

<script>
let solarChart;
function fmtTime(ts) {
  const d = new Date(ts * 1000);
  return d.toLocaleTimeString([], {hour:'2-digit', minute:'2-digit'});
}
async function loadHistory() {
  try {
    const r = await fetch('/solar-history');
    const data = await r.json();
    const labels = data.map(p => fmtTime(p.t));
    const portCurrents = data.map(p => p.p);
    const stbdCurrents = data.map(p => p.s);

    if (!solarChart) {
      solarChart = new Chart(document.getElementById('solarChart'), {
        type: 'line',
        data: {
          labels,
          datasets: [
            {
              label: 'Port Solar (A)',
              data: portCurrents,
              borderColor: '#ffb020',
              backgroundColor: 'rgba(255, 176, 32, 0.1)',
              fill: false,
              tension: 0.3,
              pointRadius: 0
            },
            {
              label: 'Starboard Solar (A)',
              data: stbdCurrents,
              borderColor: '#5b9dff',
              backgroundColor: 'rgba(91, 157, 255, 0.1)',
              fill: false,
              tension: 0.3,
              pointRadius: 0
            }
          ]
        },
        options: {
          responsive: true,
          scales: {
            x: { ticks: { color: '#8ea0b3', maxTicksLimit: 12 } },
            y: { ticks: { color: '#8ea0b3' }, beginAtZero: true }
          },
          plugins: {
            legend: { labels: { color: '#e8eef4' } }
          }
        }
      });
    } else {
      solarChart.data.labels = labels;
      solarChart.data.datasets[0].data = portCurrents;
      solarChart.data.datasets[1].data = stbdCurrents;
      solarChart.update();
    }
  } catch (e) {
    console.error(e);
  }
}
loadHistory();
setInterval(loadHistory, 60000);
</script>
</body>
</html>
)HTML";

void handleSolarPage() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", SOLAR_PAGE_HTML);
}

// ---------------------------------------------------------------------
// Rolling 24-hour Wind Speed History & Web Page
// ---------------------------------------------------------------------
void pollWindHistory() {
  if (!windFix.valid) return;
  uint32_t now = millis();
  if (lastWind24hSampleAt != 0 && now - lastWind24hSampleAt < WIND_24H_INTERVAL_MS) return;
  lastWind24hSampleAt = now;

  float peak = (windIntervalMaxSpeed > 0.0f) ? windIntervalMaxSpeed : (float)windFix.windSpeed;
  wind24hHistory[wind24hHead] = { currentTimestamp(), (float)windFix.windSpeed, peak, (float)windFix.windAngle };
  wind24hHead = (wind24hHead + 1) % WIND_24H_SIZE;
  if (wind24hCount < WIND_24H_SIZE) wind24hCount++;

  windIntervalMaxSpeed = (float)windFix.windSpeed;
}

char windHistoryBuf[10240];

void handleWindHistory() {
  int pos = 0;
  pos += snprintf(windHistoryBuf + pos, sizeof(windHistoryBuf) - pos, "[");
  int start = (wind24hHead - wind24hCount + WIND_24H_SIZE) % WIND_24H_SIZE;
  for (int i = 0; i < wind24hCount; i++) {
    if (pos >= (int)sizeof(windHistoryBuf) - 80) break;
    int idx = (start + i) % WIND_24H_SIZE;
    pos += snprintf(windHistoryBuf + pos, sizeof(windHistoryBuf) - pos,
                     "%s{\"t\":%u,\"s\":%.1f,\"m\":%.1f,\"a\":%.1f}",
                     (i > 0) ? "," : "",
                     wind24hHistory[idx].timestamp,
                     wind24hHistory[idx].speed,
                     wind24hHistory[idx].maxSpeed,
                     wind24hHistory[idx].angle);
  }
  pos += snprintf(windHistoryBuf + pos, sizeof(windHistoryBuf) - pos, "]");
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", windHistoryBuf);
}

const char WIND_PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Wind Speed History (24h)</title>
<script src="https://cdn.jsdelivr.net/npm/chart.js@4"></script>
<style>
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent: #3ddc84; --orange: #ffb020; --blue: #5b9dff; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 24px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  .wrap { max-width: 900px; margin: 0 auto; }
  .header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 20px; gap: 12px; flex-wrap: wrap; }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0; }
  .sub { color: var(--muted); font-size: 0.9rem; margin-top: 4px; }
  .sub strong { color: var(--orange); font-variant-numeric: tabular-nums; }
  .back-btn {
    color: var(--muted); text-decoration: none; font-size: 0.9rem;
    padding: 6px 12px; border: 1px solid var(--border); border-radius: 8px; background: var(--card);
  }
  .back-btn:hover { color: var(--text); }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 20px; }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <div>
      <h1>Wind Speed (Last 24 Hours)</h1>
      <div class="sub">24h Max: <strong id="max-24h">-- kt</strong></div>
    </div>
    <a href="/" class="back-btn">&larr; Dashboard</a>
  </div>
  <div class="card">
    <canvas id="windChart" height="120"></canvas>
  </div>
</div>

<script>
let windChart;
function fmtTime(ts) {
  const d = new Date(ts * 1000);
  return d.toLocaleTimeString([], {hour:'2-digit', minute:'2-digit'});
}
async function loadHistory() {
  try {
    const r = await fetch('/wind-history');
    const data = await r.json();
    const labels = data.map(p => fmtTime(p.t));
    const speeds = data.map(p => p.s);
    const maxSpeeds = data.map(p => p.m ?? p.s);

    const overallMax = maxSpeeds.length ? Math.max(...maxSpeeds) : 0;
    document.getElementById('max-24h').textContent = maxSpeeds.length ? overallMax.toFixed(1) + ' kt' : '-- kt';
    const maxLineData = labels.map(() => overallMax);

    if (!windChart) {
      windChart = new Chart(document.getElementById('windChart'), {
        type: 'line',
        data: {
          labels,
          datasets: [
            {
              label: 'Wind Speed (kt)',
              data: speeds,
              borderColor: '#5b9dff',
              backgroundColor: 'rgba(91, 157, 255, 0.1)',
              fill: true,
              tension: 0.3,
              pointRadius: 0
            },
            {
              label: '10m Gust Peak (kt)',
              data: maxSpeeds,
              borderColor: '#ffb020',
              backgroundColor: 'transparent',
              fill: false,
              tension: 0.3,
              pointRadius: 0
            },
            {
              label: `24h Max (${overallMax.toFixed(1)} kt)`,
              data: maxLineData,
              borderColor: '#ff5c5c',
              borderDash: [6, 6],
              borderWidth: 1.5,
              fill: false,
              pointRadius: 0
            }
          ]
        },
        options: {
          responsive: true,
          scales: {
            x: { ticks: { color: '#8ea0b3', maxTicksLimit: 12 } },
            y: { ticks: { color: '#8ea0b3' }, beginAtZero: true }
          },
          plugins: {
            legend: { labels: { color: '#e8eef4' } }
          }
        }
      });
    } else {
      windChart.data.labels = labels;
      windChart.data.datasets[0].data = speeds;
      windChart.data.datasets[1].data = maxSpeeds;
      windChart.data.datasets[2].data = maxLineData;
      windChart.data.datasets[2].label = `24h Max (${overallMax.toFixed(1)} kt)`;
      windChart.update();
    }
  } catch (e) {
    console.error(e);
  }
}
loadHistory();
setInterval(loadHistory, 60000);
</script>
</body>
</html>
)HTML";

void handleWindPage() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", WIND_PAGE_HTML);
}

// ---------------------------------------------------------------------
// 30-Day Solar & Engine Yield / Peak Current Web Page & Endpoint
// ---------------------------------------------------------------------
char solar30dBuf[4096];

void handleSolar30dHistory() {
  int pos = 0;
  pos += snprintf(solar30dBuf + pos, sizeof(solar30dBuf) - pos, "[");
  for (int i = 0; i < solar30dCount; i++) {
    if (pos >= (int)sizeof(solar30dBuf) - 128) break;
    pos += snprintf(solar30dBuf + pos, sizeof(solar30dBuf) - pos,
                     "%s{\"day\":%u,\"pMax\":%.2f,\"sMax\":%.2f,\"pYield\":%.1f,\"sYield\":%.1f,\"eYield\":%.1f}",
                     (i > 0) ? "," : "",
                     solar30dHistory[i].epochDay,
                     solar30dHistory[i].portMaxAmps,
                     solar30dHistory[i].stbdMaxAmps,
                     solar30dHistory[i].portYieldAh,
                     solar30dHistory[i].stbdYieldAh,
                     solar30dHistory[i].engineYieldAh);
  }
  pos += snprintf(solar30dBuf + pos, sizeof(solar30dBuf) - pos, "]");
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", solar30dBuf);
}

const char YIELD_PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Daily Yield (30 Days)</title>
<script src="https://cdn.jsdelivr.net/npm/chart.js@4"></script>
<style>
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent2: #ffb020; --blue: #5b9dff; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 24px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  .wrap { max-width: 900px; margin: 0 auto; }
  .header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 20px; }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0; }
  .back-btn {
    color: var(--muted); text-decoration: none; font-size: 0.9rem;
    padding: 6px 12px; border: 1px solid var(--border); border-radius: 8px; background: var(--card);
  }
  .back-btn:hover { color: var(--text); }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 20px; margin-bottom: 20px; }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <h1>Daily Charging Yield &amp; Solar Peak (Last 30 Days)</h1>
    <a href="/" class="back-btn">&larr; Dashboard</a>
  </div>
  <div class="card">
    <canvas id="yieldChart" height="120"></canvas>
  </div>
  <div class="card">
    <canvas id="maxAmpsChart" height="120"></canvas>
  </div>
</div>

<script>
function fmtDay(epochDay) {
  const d = new Date(epochDay * 86400 * 1000);
  return (d.getUTCMonth() + 1) + '/' + d.getUTCDate();
}

async function load30d() {
  try {
    const r = await fetch('/solar-yield-history');
    const data = await r.json();
    const labels = data.map(p => fmtDay(p.day));

    new Chart(document.getElementById('yieldChart'), {
      type: 'bar',
      data: {
        labels,
        datasets: [
          { label: 'Port Yield (Ah)', data: data.map(p => p.pYield), backgroundColor: '#ffb020' },
          { label: 'Stbd Yield (Ah)', data: data.map(p => p.sYield), backgroundColor: '#5b9dff' },
          { label: 'Engine Yield (Ah)', data: data.map(p => p.eYield ?? 0), backgroundColor: '#c084fc' }
        ]
      },
      options: {
        responsive: true,
        scales: {
          x: { ticks: { color: '#8ea0b3' } },
          y: { ticks: { color: '#8ea0b3' }, beginAtZero: true }
        },
        plugins: {
          title: { display: true, text: 'Daily Yield (Ah)', color: '#e8eef4' },
          legend: { labels: { color: '#e8eef4' } }
        }
      }
    });

    new Chart(document.getElementById('maxAmpsChart'), {
      type: 'line',
      data: {
        labels,
        datasets: [
          { label: 'Port Peak (A)', data: data.map(p => p.pMax), borderColor: '#ffb020', backgroundColor: 'rgba(255, 176, 32, 0.1)', tension: 0.2 },
          { label: 'Stbd Peak (A)', data: data.map(p => p.sMax), borderColor: '#5b9dff', backgroundColor: 'rgba(91, 157, 255, 0.1)', tension: 0.2 }
        ]
      },
      options: {
        responsive: true,
        scales: {
          x: { ticks: { color: '#8ea0b3' } },
          y: { ticks: { color: '#8ea0b3' }, beginAtZero: true }
        },
        plugins: {
          title: { display: true, text: 'Daily Peak Current (A)', color: '#e8eef4' },
          legend: { labels: { color: '#e8eef4' } }
        }
      }
    });
  } catch (e) {
    console.error(e);
  }
}
load30d();
</script>
</body>
</html>
)HTML";

void handleYieldPage() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", YIELD_PAGE_HTML);
}

// ---------------------------------------------------------------------
// Rolling 24-hour Battery Shunt Current History
// ---------------------------------------------------------------------
void pollShuntHistory() {
  uint32_t now = millis();
  if (lastShunt24hSampleAt != 0 && now - lastShunt24hSampleAt < SHUNT_24H_INTERVAL_MS) return;
  lastShunt24hSampleAt = now;

  if (shuntSampleCount > 0) {
    float avgCurrent = shuntSumCurrent / (float)shuntSampleCount;

    shunt24hHistory[shunt24hHead] = { currentTimestamp(), avgCurrent };
    shunt24hHead = (shunt24hHead + 1) % SHUNT_24H_SIZE;
    if (shunt24hCount < SHUNT_24H_SIZE) shunt24hCount++;

    shuntSumCurrent = 0;
    shuntSampleCount = 0;
  }
}

char shuntHistoryBuf[8192];

void handleShuntHistory() {
  int pos = 0;
  pos += snprintf(shuntHistoryBuf + pos, sizeof(shuntHistoryBuf) - pos, "[");
  int start = (shunt24hHead - shunt24hCount + SHUNT_24H_SIZE) % SHUNT_24H_SIZE;
  for (int i = 0; i < shunt24hCount; i++) {
    if (pos >= (int)sizeof(shuntHistoryBuf) - 64) break;
    int idx = (start + i) % SHUNT_24H_SIZE;
    pos += snprintf(shuntHistoryBuf + pos, sizeof(shuntHistoryBuf) - pos,
                     "%s{\"t\":%u,\"c\":%.2f}",
                     (i > 0) ? "," : "",
                     shunt24hHistory[idx].timestamp, shunt24hHistory[idx].current);
  }
  pos += snprintf(shuntHistoryBuf + pos, sizeof(shuntHistoryBuf) - pos, "]");
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", shuntHistoryBuf);
}

const char SHUNT_PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Battery Shunt History (24h)</title>
<script src="https://cdn.jsdelivr.net/npm/chart.js@4"></script>
<style>
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent: #3ddc84; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 24px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  .wrap { max-width: 900px; margin: 0 auto; }
  .header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 20px; }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0; }
  .back-btn {
    color: var(--muted); text-decoration: none; font-size: 0.9rem;
    padding: 6px 12px; border: 1px solid var(--border); border-radius: 8px; background: var(--card);
  }
  .back-btn:hover { color: var(--text); }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 20px; }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <h1>Battery Current (Last 24 Hours)</h1>
    <a href="/" class="back-btn">&larr; Dashboard</a>
  </div>
  <div class="card">
    <canvas id="shuntChart" height="120"></canvas>
  </div>
</div>

<script>
let shuntChart;
function fmtTime(ts) {
  const d = new Date(ts * 1000);
  return d.toLocaleTimeString([], {hour:'2-digit', minute:'2-digit'});
}
async function loadHistory() {
  try {
    const r = await fetch('/shunt-history');
    const data = await r.json();
    const labels = data.map(p => fmtTime(p.t));
    const currents = data.map(p => p.c);

    if (!shuntChart) {
      shuntChart = new Chart(document.getElementById('shuntChart'), {
        type: 'line',
        data: {
          labels,
          datasets: [{
            label: 'Current (A)',
            data: currents,
            borderColor: '#3ddc84',
            backgroundColor: 'rgba(61, 220, 132, 0.1)',
            fill: true,
            tension: 0.3,
            pointRadius: 0
          }]
        },
        options: {
          responsive: true,
          scales: {
            x: { ticks: { color: '#8ea0b3', maxTicksLimit: 12 } },
            y: { ticks: { color: '#8ea0b3' } }
          },
          plugins: {
            legend: { labels: { color: '#e8eef4' } }
          }
        }
      });
    } else {
      shuntChart.data.labels = labels;
      shuntChart.data.datasets[0].data = currents;
      shuntChart.update();
    }
  } catch (e) {
    console.error(e);
  }
}
loadHistory();
setInterval(loadHistory, 60000);
</script>
</body>
</html>
)HTML";

void handleShuntPage() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", SHUNT_PAGE_HTML);
}

// ---------------------------------------------------------------------
// Rolling 24-hour Temperature History
// ---------------------------------------------------------------------
void pollTempHistory() {
  if (!tempLatest.valid) return;
  uint32_t now = millis();
  if (lastTemp24hSampleAt != 0 && now - lastTemp24hSampleAt < TEMP_24H_INTERVAL_MS) return;
  lastTemp24hSampleAt = now;

  float c1 = (tempLatest.celsius[0] != DEVICE_DISCONNECTED_C) ? (float)tempLatest.celsius[0] : -999.0f;
  float c2 = (tempLatest.celsius[1] != DEVICE_DISCONNECTED_C) ? (float)tempLatest.celsius[1] : -999.0f;
  float out = (tempLatest.celsius[2] != DEVICE_DISCONNECTED_C) ? (float)tempLatest.celsius[2] : -999.0f;

  temp24hHistory[temp24hHead] = { currentTimestamp(), c1, c2, out };
  temp24hHead = (temp24hHead + 1) % TEMP_24H_SIZE;
  if (temp24hCount < TEMP_24H_SIZE) temp24hCount++;
}

char tempHistoryBuf[12288];

void handleTempsHistory() {
  int pos = 0;
  pos += snprintf(tempHistoryBuf + pos, sizeof(tempHistoryBuf) - pos, "[");
  int start = (temp24hHead - temp24hCount + TEMP_24H_SIZE) % TEMP_24H_SIZE;
  for (int i = 0; i < temp24hCount; i++) {
    if (pos >= (int)sizeof(tempHistoryBuf) - 128) break;
    int idx = (start + i) % TEMP_24H_SIZE;
    pos += snprintf(tempHistoryBuf + pos, sizeof(tempHistoryBuf) - pos,
                     "%s{\"t\":%u,\"c1\":%.1f,\"c2\":%.1f,\"out\":%.1f}",
                     (i > 0) ? "," : "",
                     temp24hHistory[idx].timestamp,
                     temp24hHistory[idx].cabin1,
                     temp24hHistory[idx].cabin2,
                     temp24hHistory[idx].outside);
  }
  pos += snprintf(tempHistoryBuf + pos, sizeof(tempHistoryBuf) - pos, "]");
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", tempHistoryBuf);
}

const char TEMPS_PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Temperature History (24h)</title>
<script src="https://cdn.jsdelivr.net/npm/chart.js@4"></script>
<style>
  :root {
    --bg: #0f1720; --card: #182634; --text: #e8eef4; --muted: #8ea0b3;
    --accent: #3ddc84; --blue: #5b9dff; --orange: #ffb020; --border: #24384a;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 24px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
  }
  .wrap { max-width: 900px; margin: 0 auto; }
  .header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 20px; }
  h1 { font-size: 1.3rem; font-weight: 600; margin: 0; }
  .back-btn {
    color: var(--muted); text-decoration: none; font-size: 0.9rem;
    padding: 6px 12px; border: 1px solid var(--border); border-radius: 8px; background: var(--card);
  }
  .back-btn:hover { color: var(--text); }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 20px; }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <h1>Temperatures (Last 24 Hours)</h1>
    <a href="/" class="back-btn">&larr; Dashboard</a>
  </div>
  <div class="card">
    <canvas id="tempChart" height="120"></canvas>
  </div>
</div>

<script>
let tempChart;
function fmtTime(ts) {
  const d = new Date(ts * 1000);
  return d.toLocaleTimeString([], {hour:'2-digit', minute:'2-digit'});
}
async function loadHistory() {
  try {
    const r = await fetch('/temps-history');
    const data = await r.json();
    const labels = data.map(p => fmtTime(p.t));
    const c1Vals = data.map(p => p.c1 === -999 ? null : p.c1);
    const c2Vals = data.map(p => p.c2 === -999 ? null : p.c2);
    const outVals = data.map(p => p.out === -999 ? null : p.out);

    if (!tempChart) {
      tempChart = new Chart(document.getElementById('tempChart'), {
        type: 'line',
        data: {
          labels,
          datasets: [
            {
              label: 'Cabin1 (°C)',
              data: c1Vals,
              borderColor: '#3ddc84',
              backgroundColor: 'rgba(61, 220, 132, 0.1)',
              tension: 0.3,
              pointRadius: 0,
              spanGaps: true
            },
            {
              label: 'Cabin2 (°C)',
              data: c2Vals,
              borderColor: '#5b9dff',
              backgroundColor: 'rgba(91, 157, 255, 0.1)',
              tension: 0.3,
              pointRadius: 0,
              spanGaps: true
            },
            {
              label: 'Outside (°C)',
              data: outVals,
              borderColor: '#ffb020',
              backgroundColor: 'rgba(255, 176, 32, 0.1)',
              tension: 0.3,
              pointRadius: 0,
              spanGaps: true
            }
          ]
        },
        options: {
          responsive: true,
          scales: {
            x: { ticks: { color: '#8ea0b3', maxTicksLimit: 12 } },
            y: { ticks: { color: '#8ea0b3' } }
          },
          plugins: {
            legend: { labels: { color: '#e8eef4' } }
          }
        }
      });
    } else {
      tempChart.data.labels = labels;
      tempChart.data.datasets[0].data = c1Vals;
      tempChart.data.datasets[1].data = c2Vals;
      tempChart.data.datasets[2].data = outVals;
      tempChart.update();
    }
  } catch (e) {
    console.error(e);
  }
}
loadHistory();
setInterval(loadHistory, 60000);
</script>
</body>
</html>
)HTML";

void handleTempsPage() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", TEMPS_PAGE_HTML);
}

void handleRoot() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", PAGE_HTML);
}

void handleData() {
  uint32_t now = millis();
  char buf[3900];

  double tankMaxPct = tankLevelMaxLast1h(now);
  bool tankMaxValid = tankMaxPct >= 0;

  char tankMaxPctStr[16] = "null";
  if (tankMaxValid) snprintf(tankMaxPctStr, sizeof(tankMaxPctStr), "%.1f", tankMaxPct);

  // Time formatting (Prefers GPS time if valid/recent, falls back to NTP/system time)
  char timeStr[40] = "";
  bool timeValid = false;
  uint32_t timeAgeMs = 0;

  time_t nowEpoch = time(nullptr);
  if (nowEpoch > 1700000000) {
    struct tm localTm;
    localtime_r(&nowEpoch, &localTm);
    strftime(timeStr, sizeof(timeStr), "%I:%M:%S %p", &localTm);
    timeValid = true;
    if (gpsTimeValid) {
      timeAgeMs = now - gpsTimeLastSet;
    } else {
      timeAgeMs = 0; 
    }
  }

  char dawnStr[16] = "null", riseStr[16] = "null", setStr[16] = "null", duskStr[16] = "null";
  bool sunValid = false;
  if (gpsFix.valid && timeValid) {
    SunTimes st = calculateSunTimes(gpsFix.lat, gpsFix.lon, nowEpoch);
    if (st.valid) {
      struct tm t;
      localtime_r(&st.civilDawn, &t); strftime(dawnStr, sizeof(dawnStr), "\"%I:%M %p\"", &t);
      localtime_r(&st.sunrise, &t);   strftime(riseStr, sizeof(riseStr), "\"%I:%M %p\"", &t);
      localtime_r(&st.sunset, &t);    strftime(setStr, sizeof(setStr), "\"%I:%M %p\"", &t);
      localtime_r(&st.civilDusk, &t);  strftime(duskStr, sizeof(duskStr), "\"%I:%M %p\"", &t);
      sunValid = true;
    }
  }

  // Compute current tide height, trend, and next High/Low events
  float tideCurH = 0.0f;
  const char* tideTrend = "Unknown";
  char nextHighStr[32] = "—";
  char nextLowStr[32] = "—";
  bool tideComputed = false;

  if (tideData.valid && timeValid && tideData.curveCount >= 2) {
    for (int i = 0; i < tideData.curveCount - 1; i++) {
      uint32_t t0 = tideData.curve[i].timestamp;
      uint32_t t1 = tideData.curve[i + 1].timestamp;
      if ((uint32_t)nowEpoch >= t0 && (uint32_t)nowEpoch <= t1 && t1 > t0) {
        float frac = (float)((uint32_t)nowEpoch - t0) / (float)(t1 - t0);
        float h0 = tideData.curve[i].heightM;
        float h1 = tideData.curve[i + 1].heightM;
        tideCurH = h0 + frac * (h1 - h0);
        float rateMPerHr = (h1 - h0) * 3600.0f / (float)(t1 - t0);
        if (rateMPerHr > 0.05f) tideTrend = "Rising";
        else if (rateMPerHr < -0.05f) tideTrend = "Falling";
        else tideTrend = "Slack";
        tideComputed = true;
        break;
      }
    }

    bool foundHigh = false, foundLow = false;
    for (int i = 0; i < tideData.eventCount; i++) {
      if (tideData.events[i].timestamp > (uint32_t)nowEpoch) {
        struct tm evTm;
        time_t evEpoch = (time_t)tideData.events[i].timestamp;
        localtime_r(&evEpoch, &evTm);
        char tBuf[16];
        strftime(tBuf, sizeof(tBuf), "%I:%M %p", &evTm);

        if (tideData.events[i].isHigh && !foundHigh) {
          snprintf(nextHighStr, sizeof(nextHighStr), "%s (%.1f ft)", tBuf, tideData.events[i].heightM * 3.28084f);
          foundHigh = true;
        } else if (!tideData.events[i].isHigh && !foundLow) {
          snprintf(nextLowStr, sizeof(nextLowStr), "%s (%.1f ft)", tBuf, tideData.events[i].heightM * 3.28084f);
          foundLow = true;
        }
        if (foundHigh && foundLow) break;
      }
    }
  }

  char cabin1Str[16] = "null", cabin2Str[16] = "null", outsideStr[16] = "null";
  if (tempLatest.celsius[0] != DEVICE_DISCONNECTED_C) snprintf(cabin1Str, sizeof(cabin1Str), "%.1f", tempLatest.celsius[0]);
  if (tempLatest.celsius[1] != DEVICE_DISCONNECTED_C) snprintf(cabin2Str, sizeof(cabin2Str), "%.1f", tempLatest.celsius[1]);
  if (tempLatest.celsius[2] != DEVICE_DISCONNECTED_C) snprintf(outsideStr, sizeof(outsideStr), "%.1f", tempLatest.celsius[2]);

  int len = snprintf(buf, sizeof(buf),
    "{"
      "\"shunt\":{"
        "\"valid\":%s,\"ageMs\":%lu,\"rssi\":%d,"
        "\"voltage\":%.3f,\"current\":%.3f,\"soc\":%.1f,"
        "\"consumedAh\":%.2f,\"remainingMinutes\":%u,"
        "\"temperature\":%.1f,\"auxVoltage\":%.3f,"
        "\"alarmLowVoltage\":%s,\"alarmHighVoltage\":%s,"
        "\"alarmLowSOC\":%s,\"alarmLowTemperature\":%s,\"alarmHighTemperature\":%s"
      "},"
      "\"sun\":{\"valid\":%s,\"dawn\":%s,\"rise\":%s,\"set\":%s,\"dusk\":%s},"
      "\"solarPort\":{"
        "\"valid\":%s,\"ageMs\":%lu,"
        "\"chargeState\":\"%s\",\"batteryVoltage\":%.3f,\"batteryCurrent\":%.3f,"
        "\"panelPower\":%.1f,\"yieldToday\":%u,"
        "\"maxCurrent10h\":%.3f"
      "},"
      "\"solarStbd\":{"
        "\"valid\":%s,\"ageMs\":%lu,"
        "\"chargeState\":\"%s\",\"batteryVoltage\":%.3f,\"batteryCurrent\":%.3f,"
        "\"panelPower\":%.1f,\"yieldToday\":%u,"
        "\"maxCurrent10h\":%.3f"
      "},"
      "\"temps\":{\"valid\":%s,\"ageMs\":%lu,\"cabin1C\":%s,\"cabin2C\":%s,\"outsideC\":%s},"
      "\"gps\":{\"valid\":%s,\"ageMs\":%lu,\"msgCount\":%lu,\"lastMsg\":\"%s\"},"
      "\"wind\":{\"valid\":%s,\"ageMs\":%lu,\"msgCount\":%lu,\"angle\":%.1f,\"speed\":%.1f,\"units\":\"%c\",\"lastMsg\":\"%s\"},"
      "\"ais\":{\"valid\":%s,\"ageMs\":%lu,\"msgCount\":%lu,\"lastMsg\":\"%s\"},"
      "\"heading\":{\"valid\":%s,\"ageMs\":%lu,\"deg\":%.1f},"
      "\"timeInfo\":{\"valid\":%s,\"ageMs\":%lu,\"text\":\"%s\"},"
      "\"heater\":{\"valid\":%s,\"ageMs\":%lu,\"rateLph\":%.2f,\"todayLiters\":%.3f,\"totalLiters\":%.3f,\"pulses\":%lu,"
        "\"tankValid\":%s,\"tankStale\":%s,\"tankCapacityLiters\":%.1f,"
        "\"tankMaxPct1h\":%s"
      "},"
      "\"tides\":{\"valid\":%s,\"ageMs\":%lu,\"station\":\"%s\",\"distKm\":%.1f,\"heightM\":%.2f,\"trend\":\"%s\",\"nextHigh\":\"%s\",\"nextLow\":\"%s\"},"
      "\"system\":{\"uptimeSec\":%lu}"
    "}",
    shuntLatest.valid ? "true" : "false",
    (unsigned long)(shuntLatest.valid ? now - shuntLatest.lastUpdate : 0),
    shuntLatest.rssi,
    shuntLatest.data.voltage, shuntLatest.data.current, shuntLatest.data.soc,
    shuntLatest.data.consumedAh, shuntLatest.data.remainingMinutes,
    shuntLatest.data.temperature, shuntLatest.data.auxVoltage,
    shuntLatest.data.alarmLowVoltage ? "true" : "false",
    shuntLatest.data.alarmHighVoltage ? "true" : "false",
    shuntLatest.data.alarmLowSOC ? "true" : "false",
    shuntLatest.data.alarmLowTemperature ? "true" : "false",
    shuntLatest.data.alarmHighTemperature ? "true" : "false",
    sunValid ? "true" : "false",
    dawnStr, riseStr, setStr, duskStr,
    solarPortLatest.valid ? "true" : "false",
    (unsigned long)(solarPortLatest.valid ? now - solarPortLatest.lastUpdate : 0),
    chargeStateName(solarPortLatest.data.chargeState),
    solarPortLatest.data.batteryVoltage, solarPortLatest.data.batteryCurrent,
    solarPortLatest.data.panelPower, solarPortLatest.data.yieldToday,
    solarMaxCurrentLast10h(solarPortHistoryTracker, now),
    solarStbdLatest.valid ? "true" : "false",
    (unsigned long)(solarStbdLatest.valid ? now - solarStbdLatest.lastUpdate : 0),
    chargeStateName(solarStbdLatest.data.chargeState),
    solarStbdLatest.data.batteryVoltage, solarStbdLatest.data.batteryCurrent,
    solarStbdLatest.data.panelPower, solarStbdLatest.data.yieldToday,
    solarMaxCurrentLast10h(solarStbdHistoryTracker, now),
    tempLatest.valid ? "true" : "false",
    (unsigned long)(tempLatest.valid ? now - tempLatest.lastUpdate : 0),
    cabin1Str, cabin2Str, outsideStr,
    gpsLinkStatus.everSeen ? "true" : "false",
    (unsigned long)(gpsLinkStatus.everSeen ? now - gpsLinkStatus.lastSentence : 0),
    (unsigned long)gpsMsgCount,
    gpsLastMsg.c_str(),
    windLinkStatus.everSeen ? "true" : "false",
    (unsigned long)(windLinkStatus.everSeen ? now - windLinkStatus.lastSentence : 0),
    (unsigned long)windMsgCount,
    windFix.windAngle,
    windFix.windSpeed,
    windFix.units,
    windLastMsg.c_str(),
    aisLinkStatus.everSeen ? "true" : "false",
    (unsigned long)(aisLinkStatus.everSeen ? now - aisLinkStatus.lastByte : 0),
    (unsigned long)aisMsgCount,
    aisLastMsg.c_str(),
    heaterLatest.headingValid ? "true" : "false",
    (unsigned long)(heaterLatest.headingValid ? now - heaterLatest.headingLastUpdate : 0),
    heaterLatest.headingDeg,
    timeValid ? "true" : "false",
    (unsigned long)timeAgeMs,
    timeStr,
    heaterLatest.valid ? "true" : "false",
    (unsigned long)(heaterLatest.valid ? now - heaterLatest.lastUpdate : 0),
    heaterLatest.rateLph,
    heaterLatest.todayLiters,
    heaterLatest.totalLiters,
    (unsigned long)heaterLatest.pulses,
    heaterLatest.tankSeen ? "true" : "false",
    heaterLatest.tankStale ? "true" : "false",
    heaterLatest.tankCapacityLiters,
    tankMaxPctStr,
    tideComputed ? "true" : "false",
    (unsigned long)(tideData.valid ? now - tideData.lastFetchMs : 0),
    tideData.stationName,
    tideData.stationDistKm,
    tideCurH,
    tideTrend,
    nextHighStr,
    nextLowStr,
    (unsigned long)(millis() / 1000)
  );

  (void)len;
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", buf);
}

uint32_t wifiDownSince = 0;
uint32_t lastReconnectAttempt = 0;
const uint32_t WIFI_RECONNECT_RETRY_MS = 15000UL;
const uint32_t WIFI_FORCE_RESTART_MS   = 180000UL;

void maintainWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    wifiDownSince = 0;
    return;
  }
  uint32_t now = millis();
  if (wifiDownSince == 0) {
    wifiDownSince = now;
    Serial.println("WiFi dropped - will attempt to reconnect");
  }
  if (now - wifiDownSince > WIFI_FORCE_RESTART_MS) {
    Serial.println("WiFi down for 3+ minutes - restarting");
    delay(200);
    ESP.restart();
  }
  if (now - lastReconnectAttempt > WIFI_RECONNECT_RETRY_MS) {
    lastReconnectAttempt = now;
    Serial.println("Attempting WiFi reconnect...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

void setup() {
  esp_log_level_set("*", ESP_LOG_NONE);

  loadSolar30dHistory();

  server.on("/solar", handleSolarPage);
  server.on("/solar-history", handleSolarHistory);
  server.on("/solar-yield", handleYieldPage);
  server.on("/solar-yield-history", handleSolar30dHistory);
  server.on("/shunt", handleShuntPage);
  server.on("/shunt-history", handleShuntHistory);
  server.on("/temps", handleTempsPage);
  server.on("/temps-history", handleTempsHistory);
  server.on("/wind", handleWindPage);
  server.on("/wind-history", handleWindHistory);
  server.on("/nmea", handleNmeaPage);
  server.on("/tides", handleTidesPage);
  server.on("/tide-history", handleTideHistory);

  victron.setMinInterval(100);

  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(200);
  Serial.println("\nVictron BLE Monitor starting...");

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(DEVICE_HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");

  const uint32_t WIFI_CONNECT_TIMEOUT_MS = 60000;
  uint32_t wifiWaitStart = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - wifiWaitStart > WIFI_CONNECT_TIMEOUT_MS) {
      Serial.println("\nWiFi didn't connect within 60s - restarting to retry.");
      delay(200);
      ESP.restart();
    }
    delay(400);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected. IP address: ");
  Serial.println(WiFi.localIP());
  Serial.print("Hostname: ");
  Serial.println(DEVICE_HOSTNAME);

  // Configure NTP backup (pool.ntp.org / time.nist.gov)
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");

  // Set TZ AFTER configTime() - configTime() overwrites TZ with UTC
  setenv("TZ", "MST7", 1);
  tzset();

  #if !defined(CONFIG_IDF_TARGET_ESP32S3)
  esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
  #endif

  // Initialize Local NMEA Hardware Serials
  SerialGPS.begin(4800, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.printf("GPS Serial initialized on RX:%d TX:%d at 4800 baud\n", GPS_RX_PIN, GPS_TX_PIN);

  SerialWind.begin(4800, SERIAL_8N1, WIND_RX_PIN, WIND_TX_PIN);
  Serial.printf("Wind Serial initialized on RX:%d TX:%d at 4800 baud\n", WIND_RX_PIN, WIND_TX_PIN);

  SerialAIS.begin(38400, SERIAL_8N1, AIS_RX_PIN, AIS_TX_PIN);
  Serial.printf("AIS Serial initialized on RX:%d TX:%d at 38400 baud\n", AIS_RX_PIN, AIS_TX_PIN);

  udpNmea.begin(NMEA_UDP_PORT);
  Serial.println("NMEA UDP broadcast initialized on port 10110.");

  victron.begin(5);
  victron.setCallback(onVictronData);
  victron.setMinInterval(1000);

  victron.addDevice("Port Solar", SOLAR_PORT_MAC, SOLAR_PORT_KEY, DEVICE_TYPE_SOLAR_CHARGER);
  victron.addDevice("Starboard Solar", SOLAR_STBD_MAC, SOLAR_STBD_KEY, DEVICE_TYPE_SOLAR_CHARGER);
  victron.addDevice("Battery Shunt", SHUNT_MAC, SHUNT_KEY, DEVICE_TYPE_BATTERY_MONITOR);

  telemetryUdp.begin(TELEMETRY_UDP_PORT);
  Serial.print("Listening for heater telemetry on UDP:");
  Serial.println(TELEMETRY_UDP_PORT);

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();
  setupOTA();
  Serial.println("Web server started.");
  Serial.println("Dashboard: http://192.168.8.66/");
  Serial.println("OTA Page:  http://192.168.8.66/update");

  esp_task_wdt_deinit();
  esp_task_wdt_config_t wdtConfig = {
    .timeout_ms = 20000,
    .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
    .trigger_panic = true
  };
  esp_task_wdt_init(&wdtConfig);
  esp_task_wdt_add(NULL);
  Serial.println("Task watchdog armed (20s).");

  tempSensors.begin();
  tempSensors.setWaitForConversion(false);

  for (int i = 0; i < TEMP_PROBE_COUNT; i++) {
    tempProbeAddr[i][0] = 0x28;
    for (int b = 0; b < 6; b++) tempProbeAddr[i][1 + b] = TEMP_PROBE_SERIAL[i][b];
    tempProbeAddr[i][7] = OneWire::crc8(tempProbeAddr[i], 7);
  }

  int probesFound = tempSensors.getDeviceCount();
  Serial.printf("Temp probes found: %d (expected %d)\n", probesFound, TEMP_PROBE_COUNT);
  for (int i = 0; i < TEMP_PROBE_COUNT; i++) {
    bool present = tempSensors.isConnected(tempProbeAddr[i]);
    Serial.printf("  %-8s ", TEMP_PROBE_NAMES[i]);
    for (uint8_t b = 0; b < 8; b++) Serial.printf("%02X", tempProbeAddr[i][b]);
    Serial.println(present ? " - found" : " - NOT FOUND (check wiring)");
  }
}

void loop() {
  esp_task_wdt_reset();
  maintainWiFi();

  if (WiFi.status() == WL_CONNECTED) {
    ArduinoOTA.handle();
  }
  server.handleClient();

  if (otaInProgress) {
    delay(10);
    return;
  }

  pollGpsSerial();
  pollWindSerial();
  pollAisSerial();

  victron.loop();
  pollTelemetry();
  pollTemps();
  pollTides();
  pollSolarHistory();
  pollSolar30dHistory();
  pollShuntHistory();
  pollTempHistory();
  pollWindHistory();
}