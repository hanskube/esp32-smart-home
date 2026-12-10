// ============================================================================
// AUSSEN-ESP v4 – Deep Sleep (09.12.2026)
//
// - alle 2 min aufwachen, EINE Messung (BME280 Forced Mode mit 4x Oversampling),
//   Wert im RTC-Speicher ablegen, sofort wieder schlafen (< 0,5 s wach, kein WLAN)
// - je 10 min (:00, :10, :20 ...) aus den 5 Messungen den MEDIAN bilden
//   (ein einzelner Ausreisser durch Windstoss/Sonne fliegt damit raus)
// - alle 10 min kurz ins WLAN: neuester Wert an den Mac (Innen-Display bleibt frisch)
// - um :00 und :30 zusaetzlich (max. 10 s WLAN):
//     * lokal (Mac-Broker, retained): neuester 10-min-Wert -> Innen-ESP
//     * Adafruit IO per HTTPS: alle offenen 10-min-Werte MIT ihrer Uhrzeit
//   klappt es nicht: Werte bleiben gespeichert (bis 4 h) und gehen beim
//   naechsten Termin mit. Es gibt keine Wiederholungs-Schleifen mehr.
// - Uhrzeit per NTP bei jedem Senden (die interne Uhr laeuft im Schlaf weiter)
// - WARTUNGSMODUS: nach Strom-an oder Reset-Knopf (EN) bleibt der ESP 3 min
//   wach (zum Hochladen / Serial Monitor) und sendet sofort einen Messwert.
// Strom: Waveshare Solar Power Manager (D), 5-V-Ausgang (getestet 09.12.2026)
// ============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <esp_sleep.h>
#include <esp_sntp.h>
#include <time.h>
#include <math.h>
#include "secrets.h"   // WIFI_SSID, WIFI_PASS, ... (see secrets.example.h)

// ==========================================
// WLAN
// ==========================================

const char* ssid = WIFI_SSID;
const char* password = WIFI_PASS;

// ==========================================
// Lokaler MQTT-Broker auf deinem Mac
// ==========================================

const char* localBrokerIP = LOCAL_BROKER_IP;
const int localBrokerPort = 1883;

// ==========================================
// Adafruit IO
// ==========================================

const char* aioServer = "io.adafruit.com";
const int aioPort = 1883;
const char* aioUsername = AIO_USER;
const char* aioKey = AIO_KEY;

// ==========================================
// Uhrzeit / NTP
// ==========================================

const char* ntpServer = "pool.ntp.org";

// Deutschland: automatische Sommer-/Winterzeit
const char* timezone = "CET-1CEST,M3.5.0/2,M10.5.0/3";

bool timeSynchronized = false;


// ==========================================
// Einstellungen
// ==========================================

constexpr uint32_t MESS_TAKT_S = 120;          // alle 2 min messen
constexpr uint32_t BLOCK_S = 600;              // 10-min-Bloecke
constexpr uint32_t SENDE_TAKT_S = 1800;        // um :00 und :30 senden
constexpr int PROBEN_PRO_BLOCK = 5;
constexpr int OFFEN_MAX = 24;                  // 24 x 10 min = 4 h Puffer
constexpr unsigned long WLAN_TIMEOUT_MS = 10000;
constexpr unsigned long WARTUNG_MS = 3UL * 60UL * 1000UL;

// ==========================================
// RTC-Speicher (ueberlebt den Deep Sleep, nicht aber Strom-aus)
// ==========================================

struct Block { uint32_t ts; float t, h, p; };  // ts = Blockbeginn (Unix, UTC), 0 = Uhrzeit unbekannt

RTC_DATA_ATTR uint32_t blockStart = 0;         // laufender 10-min-Block
RTC_DATA_ATTR int probenN = 0;
RTC_DATA_ATTR float probeT[PROBEN_PRO_BLOCK], probeH[PROBEN_PRO_BLOCK], probeP[PROBEN_PRO_BLOCK];
RTC_DATA_ATTR Block offen[OFFEN_MAX];           // fertige 10-min-Werte, noch nicht bei Adafruit
RTC_DATA_ATTR int offenN = 0;
RTC_DATA_ATTR Block neuester = {0, NAN, NAN, NAN};
RTC_DATA_ATTR bool neuLokalGesendet = true;
RTC_DATA_ATTR uint8_t wlanBssid[6];
RTC_DATA_ATTR int32_t wlanKanal = 0;            // 0 = noch unbekannt
RTC_DATA_ATTR uint32_t fehlversuche = 0;
RTC_DATA_ATTR uint8_t lokalFehler = 0;          // Fehlversuche zum Mac-Broker in Folge

Adafruit_BME280 bme;
WiFiClient lokalNetz;
PubSubClient lokal(lokalNetz);

// ==========================================
// Hilfen
// ==========================================

bool zeitOk() { return time(nullptr) > 1700000000; }

float median(float* w, int n) {
  for (int i = 1; i < n; i++) {               // Insertion Sort (max. 5 Werte)
    float x = w[i]; int j = i - 1;
    while (j >= 0 && w[j] > x) { w[j + 1] = w[j]; j--; }
    w[j + 1] = x;
  }
  return (n % 2) ? w[n / 2] : 0.5f * (w[n / 2 - 1] + w[n / 2]);
}

void isoZeit(uint32_t ts, char* out, size_t n) {
  time_t t = ts;
  struct tm u;
  gmtime_r(&t, &u);
  strftime(out, n, "%Y-%m-%dT%H:%M:%SZ", &u);
}

// ==========================================
// Messen
// ==========================================

bool sensorStart() {
  Wire.begin(21, 22);
  if (!bme.begin(0x76)) { Serial.println("BME280 nicht gefunden!"); return false; }
  // Forced Mode: misst nur auf Kommando -> keine Eigenerwaermung.
  // 4x Oversampling: der Sensor mittelt intern (ca. 30 ms), glaettet das Rauschen.
  bme.setSampling(Adafruit_BME280::MODE_FORCED,
                  Adafruit_BME280::SAMPLING_X4,   // Temperatur
                  Adafruit_BME280::SAMPLING_X4,   // Luftdruck
                  Adafruit_BME280::SAMPLING_X4,   // Feuchte
                  Adafruit_BME280::FILTER_OFF);
  return true;
}

// fertigen Block abschliessen: Median der Proben -> Liste "offen" + "neuester"
void blockAbschliessen() {
  if (probenN == 0) return;
  Block b;
  b.ts = blockStart;
  b.t = median(probeT, probenN);
  b.h = median(probeH, probenN);
  b.p = median(probeP, probenN);
  if (offenN >= OFFEN_MAX) {                   // Puffer voll: aeltesten Wert verwerfen
    memmove(&offen[0], &offen[1], sizeof(Block) * (OFFEN_MAX - 1));
    offenN = OFFEN_MAX - 1;
  }
  offen[offenN++] = b;
  neuester = b;
  neuLokalGesendet = false;
  Serial.printf("10-min-Wert (Median aus %d): %.2f C  %.1f %%  %.1f hPa\n", probenN, b.t, b.h, b.p);
  probenN = 0;
}

void messen() {
  bme.takeForcedMeasurement();
  float t = bme.readTemperature();
  float h = bme.readHumidity();
  float p = bme.readPressure() / 100.0f;
  if (isnan(t) || isnan(h) || isnan(p) || p < 800 || p > 1100) {
    Serial.println("Messfehler, Wert verworfen");
    return;
  }
  uint32_t jetzt = zeitOk() ? (uint32_t)time(nullptr) : 0;
  uint32_t blk = jetzt ? jetzt - (jetzt % BLOCK_S) : 0;
  // neuer 10-min-Block begonnen? -> alten abschliessen
  if (probenN > 0 && ((blk && blk != blockStart) || probenN >= PROBEN_PRO_BLOCK)) blockAbschliessen();
  if (probenN == 0) blockStart = blk;
  probeT[probenN] = t; probeH[probenN] = h; probeP[probenN] = p;
  probenN++;
  Serial.printf("Messung %d: %.2f C  %.1f %%  %.1f hPa\n", probenN, t, h, p);
}

// ==========================================
// WLAN, Uhrzeit, Senden
// ==========================================

bool wlanAn() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  if (wlanKanal > 0) WiFi.begin(ssid, password, wlanKanal, wlanBssid, true);   // schneller Weg
  else WiFi.begin(ssid, password);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WLAN_TIMEOUT_MS) delay(20);
  if (WiFi.status() != WL_CONNECTED && wlanKanal > 0) {
    // gemerkter Kanal passt nicht mehr (Router hat gewechselt): einmal normal versuchen
    wlanKanal = 0;
    WiFi.disconnect(true);
    WiFi.begin(ssid, password);
    t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < WLAN_TIMEOUT_MS) delay(20);
  }
  if (WiFi.status() != WL_CONNECTED) {
    fehlversuche++;
    Serial.printf("WLAN nicht erreichbar (%u. Fehlversuch) – Werte bleiben gespeichert\n", fehlversuche);
    return false;
  }
  wlanKanal = WiFi.channel();
  memcpy(wlanBssid, WiFi.BSSID(), 6);
  Serial.printf("WLAN verbunden nach %lu ms (RSSI %d dBm)\n", millis() - t0, WiFi.RSSI());
  return true;
}

void uhrStellen() {
  configTzTime(timezone, ntpServer);
  unsigned long t0 = millis();
  while (sntp_get_sync_status() != SNTP_SYNC_STATUS_COMPLETED && millis() - t0 < 3000) delay(20);
  timeSynchronized = zeitOk();
  if (!timeSynchronized) Serial.println("NTP: keine Uhrzeit");
}

bool lokalSenden() {
  if (isnan(neuester.t)) return true;
  lokal.setServer(localBrokerIP, localBrokerPort);
  lokal.setSocketTimeout(2);
  bool ok = false;
  for (int v = 0; v < 3 && !ok; v++) {          // bis zu 3 Versuche (der Mac antwortet nicht immer sofort)
    ok = lokal.connect("esp32-aussen-local");
    if (!ok) { Serial.printf("Lokaler Broker: Fehler %d (Versuch %d)\n", lokal.state(), v + 1); delay(300); }
  }
  if (!ok) { lokalFehler++; return false; }
  char v[16];
  snprintf(v, sizeof(v), "%.2f", neuester.t); lokal.publish("haus/aussen/temp", v, true);
  snprintf(v, sizeof(v), "%.2f", neuester.h); lokal.publish("haus/aussen/feuchte", v, true);
  snprintf(v, sizeof(v), "%.2f", neuester.p); lokal.publish("haus/aussen/luftdruck", v, true);
  if (zeitOk()) { snprintf(v, sizeof(v), "%ld", (long)time(nullptr)); lokal.publish("haus/aussen/stand", v, true); }
  lokal.loop();
  delay(50);
  lokal.disconnect();          // sauber trennen: keine Offline-Meldung beim Broker
  neuLokalGesendet = true;
  lokalFehler = 0;
  Serial.printf("Lokal gesendet: %.2f C  %.1f %%  %.1f hPa\n", neuester.t, neuester.h, neuester.p);
  return true;
}

// Ein Adafruit-Feed: alle offenen Werte in EINER Anfrage, jeweils mit ihrer Uhrzeit
bool adafruitFeed(HTTPClient& http, WiFiClientSecure& tls, const char* feed, int welcher) {
  String body = "{\"data\":[";
  for (int i = 0; i < offenN; i++) {
    float v = welcher == 0 ? offen[i].t : (welcher == 1 ? offen[i].h : offen[i].p);
    char e[96], iso[24];
    if (offen[i].ts) {
      isoZeit(offen[i].ts + BLOCK_S / 2, iso, sizeof(iso));   // Mitte des 10-min-Blocks
      snprintf(e, sizeof(e), "%s{\"value\":\"%.2f\",\"created_at\":\"%s\"}", i ? "," : "", v, iso);
    } else {
      snprintf(e, sizeof(e), "%s{\"value\":\"%.2f\"}", i ? "," : "", v);
    }
    body += e;
  }
  body += "]}";
  char url[128];
  snprintf(url, sizeof(url), "https://io.adafruit.com/api/v2/%s/feeds/%s/data/batch", aioUsername, feed);
  http.begin(tls, url);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-AIO-Key", aioKey);
  int code = http.POST(body);
  http.end();
  Serial.printf("Adafruit %s: %d Werte -> HTTP %d\n", feed, offenN, code);
  return code >= 200 && code < 300;
}

void adafruitSenden() {
  if (offenN == 0) return;
  WiFiClientSecure tls;
  tls.setInsecure();           // kein Zertifikat hinterlegt (wie bisher bei MQTT ohne TLS)
  tls.setTimeout(5);
  HTTPClient http;
  http.setReuse(true);
  http.setTimeout(5000);
  bool ok = adafruitFeed(http, tls, "temp-aussen", 0);
  if (ok) ok = adafruitFeed(http, tls, "feuchte-aussen", 1);
  if (ok) ok = adafruitFeed(http, tls, "luftdruck-aussen", 2);
  if (ok) offenN = 0;          // nur bei vollem Erfolg leeren, sonst naechstes Mal komplett nochmal
}

// Nur zum Mac (alle 10 min): kurz ins WLAN, kein HTTPS, keine Uhrzeit-Abfrage
void nurLokalSenden() {
  if (!wlanAn()) return;
  lokalSenden();
}

void allesSenden() {
  if (!wlanAn()) return;
  uhrStellen();
  lokalSenden();
  adafruitSenden();
  fehlversuche = 0;
}

// ==========================================
// Schlafen bis zum naechsten 2-min-Takt
// ==========================================

void schlafen() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  uint64_t sek = MESS_TAKT_S;
  if (zeitOk()) {
    uint32_t jetzt = (uint32_t)time(nullptr);
    sek = MESS_TAKT_S - (jetzt % MESS_TAKT_S) + 2;   // auf :00, :02, :04 ... ausrichten (+2 s Reserve)
    if (sek < 20) sek += MESS_TAKT_S;
  }
  Serial.printf("Schlafe %llu s\n", sek);
  Serial.flush();
  esp_sleep_enable_timer_wakeup(sek * 1000000ULL);
  esp_deep_sleep_start();
}

// ==========================================
// SETUP: wird bei JEDEM Aufwachen ausgefuehrt
// ==========================================

void setup() {
  setCpuFrequencyMhz(80);      // weniger Abwaerme, reicht voellig
  Serial.begin(115200);
  bool ausSchlaf = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
  bool sensorOk = sensorStart();

  if (!ausSchlaf) {
    // ---- Wartungsmodus: Strom an oder Reset-Knopf ----
    delay(300);
    Serial.println();
    Serial.println("AUSSEN-ESP v4 (Deep Sleep) – Wartungsmodus: 3 min wach");
    probenN = 0; offenN = 0; blockStart = 0; wlanKanal = 0; fehlversuche = 0;
    neuester = {0, NAN, NAN, NAN};
    if (wlanAn()) {
      uhrStellen();
      if (sensorOk) {          // sofort ein Wert, damit Innen-Display und Mac gleich etwas haben
        messen();
        neuester = {blockStart, probeT[0], probeH[0], probeP[0]};
        lokalSenden();
      }
      WiFi.disconnect(true);
      WiFi.mode(WIFI_OFF);
    }
    unsigned long t0 = millis();
    while (millis() - t0 < WARTUNG_MS) {   // Zeit zum Hochladen / Serial Monitor
      if ((millis() - t0) % 30000 < 20) Serial.printf("Wartung: noch %lu s wach\n", (WARTUNG_MS - (millis() - t0)) / 1000);
      delay(20);
    }
    schlafen();
  }

  // ---- normaler Takt ----
  int offenVorher = offenN;
  bool warGesendet = neuLokalGesendet;
  if (sensorOk) messen();
  bool neuerBlock = offenN != offenVorher || (warGesendet && !neuLokalGesendet);   // gerade ein 10-min-Wert fertig geworden

  bool sendeTermin = false;
  if (zeitOk()) {
    uint32_t jetzt = (uint32_t)time(nullptr);
    sendeTermin = (jetzt % SENDE_TAKT_S) < MESS_TAKT_S;   // die Messung kurz nach :00 bzw. :30
  } else {
    sendeTermin = offenN >= 3;                            // ohne Uhrzeit: alle 3 Bloecke
  }
  if (offenN >= OFFEN_MAX - 1) sendeTermin = true;        // Puffer fast voll
  if (sendeTermin && (offenN > 0 || !neuLokalGesendet)) {
    allesSenden();                                        // :00 / :30 -> Mac + Adafruit
  } else if (!neuLokalGesendet && (neuerBlock || lokalFehler == 1)) {
    nurLokalSenden();                                     // neuer 10-min-Wert -> Mac; nach einem Fehlschlag
  }                                                       // einmal 2 min spaeter nochmal, dann erst zum naechsten Block

  schlafen();
}

void loop() {}   // wird nie erreicht
