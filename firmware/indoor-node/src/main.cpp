//
// ============================================================================
// FENSTER INNEN - Innen-ESP32, v5 (geglaettete Werte)
//
// Architektur
// - loop() (Core 1): Sensoren, PIR/LED, Taster, Display. Nichts
// blockiert.
// - netTask (Core 0): WLAN, NTP, MQTT (lokal + Adafruit IO),
// Wetter-Abfrage.
// - micTask (Core 0): Mikrofon (I2S) -> Lautstaerke in dB (relativ).
// Datenaustausch: Variablen (volatile), Mutex fuer die Wetterdaten,
// Queue fuer ausgehende MQTT-Nachrichten.
//
// Mittelwerte / Glaettung (v5)
// - Jede Minute wird aus allen Messungen der Minute ein Mittelwert gebildet.
// - Gesendet (lokal + Adafruit IO) wird ein GLEITENDER Mittelwert ueber die
// letzten Minuten: Temperatur + Feuchte 15 min, CO2/Licht/Lautstaerke 5 min
// (CO2 bewusst kuerzer, damit Lueften sichtbar bleibt).
// - Lautstaerke: Mittel der dB-Werte -> kurze Spitzen (Tuer, Husten)
// machen die Kurve kaum noch zackig.
// - Verlauf-Seite: jeder Punkt ist der 5-min-Mittelwert.
// - Display und Warnungen zeigen weiter die aktuellen Werte.
//
// Aussenwerte (TAU/RHA) kommen per MQTT vom Aussen-ESP:
// - nach jedem (Re-)Connect werden alle Topics neu abonniert
// - retained Nachrichten werden sofort angezeigt (als "hoechstens 5 min
// alt" gewertet)
// - optionales Topic haus/aussen/status (Last Will "offline") macht die
// Werte sofort ungueltig
// - Werte bleiben 30 min gueltig (AUSSEN_TIMEOUT)
//
// Display
// - HOME ist die Hauptseite; Nebenseiten (Wetter, Verlauf, Raumklima)
// kommen kurz dazwischen
// - Warnungen: Banner in der Kopfzeile; Stufe 3 zusaetzlich einmalig
// als Vollbild
// - SCHLAFMODUS von 21:00 bis 08:00: Display stark gedimmt, statische
// Anzeige,
// Seiten schalten durch (NACHT_ROTATION), keine Warnungen. Ist das Zimmerlicht an -> normal hell. Geht
// es aus -> wieder dimmen.
// - Pause (Taster lang / Adafruit-Feed): OLED komplett aus
// - Taster kurz: naechste Seite (im Schlafmodus: Display fuer 8 s hell)
//
// ============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <SensirionI2cScd4x.h>
#include <driver/i2s.h>
#include <BH1750.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <esp_timer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include <time.h>
#include "secrets.h" // WIFI_SSID, WIFI_PASS, LOCAL_BROKER_IP, AIO_USER,
// AIO_KEY
//
// ============================================================================
// WLAN-Diagnose
//
// ============================================================================
// Gibt den konkreten ESP32-WLAN-Abbruchgrund aus (Passwort, Auth, AP,
// ...).
#ifndef WETTER_LAT   // location for the weather forecast – set your own in secrets.h
#define WETTER_LAT "52.52"
#define WETTER_LON "13.40"
#endif
void wifiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
switch (event) {
case ARDUINO_EVENT_WIFI_STA_START:
Serial.println("WLAN-EVENT: STA gestartet");
break;
case ARDUINO_EVENT_WIFI_STA_CONNECTED:
Serial.println("WLAN-EVENT: mit Access Point verbunden");
break;
case ARDUINO_EVENT_WIFI_STA_GOT_IP:
Serial.printf("WLAN-EVENT: IP erhalten: %s\n",
WiFi.localIP().toString().c_str());
break;
case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
Serial.printf("WLAN-EVENT: Verbindung getrennt, Grund=%d\n",
info.wifi_sta_disconnected.reason);
break;
default:
break;
}
}
//
// ============================================================================
// Konfiguration
//
// ============================================================================
#define DEBUG_LOOP_LAG 1 // 1 = lange Loop-Durchlaeufe (>120 ms) per
// Serial melden
// Pins
#define I2S_SCK 14
#define I2S_WS 15
#define I2S_SD 32
#define PIR_PIN 27
#define LED_PIN 26
#define LED_CHANNEL 0
#define PWM_FREQ 5000
#define PWM_RESOLUTION 8
#define BUTTON_PIN 33
// Netzwerk
static const char* TZ_INFO = "CET-1CEST,M3.5.0,M10.5.0/3";
static const int LOCAL_BROKER_PORT = 1883;
static const char* AIO_SERVER = "io.adafruit.com";
static const int AIO_PORT = 1883;
constexpr unsigned long RECONNECT_MIN = 5000;
constexpr unsigned long RECONNECT_MAX = 60000;
constexpr uint16_t MQTT_KEEPALIVE_LOCAL = 30; // s; Netz-Task kann
// waehrend Wetter-Abfrage ~20 s blockieren
constexpr uint16_t MQTT_KEEPALIVE_AIO = 60;
// Topics der Aussenwerte (vom Aussen-ESP)
static const char* T_AUSSEN_TEMP = "haus/aussen/temp";
static const char* T_AUSSEN_FEUCHTE = "haus/aussen/feuchte";
static const char* T_AUSSEN_STATUS = "haus/aussen/status"; // optional:
// "online" / "offline" (Last Will)
// ETF-Depotdaten vom lokalen Python-Tracker
static const char* T_ETF_DEPOTWERT = "haus/etf/depotwert";
static const char* T_ETF_EINSTANTD = "haus/etf/einstand";
static const char* T_ETF_GEWINN = "haus/etf/gewinn";
static const char* T_ETF_PERFORMANCE = "haus/etf/performance";
static const char* T_ETF1_PERF = "haus/etf/1/daily";
static const char* T_ETF2_PERF = "haus/etf/2/daily";
static const char* T_ETF3_PERF = "haus/etf/3/daily";
static const char* T_ETF_30D = "haus/etf/30d";
// Depot B + Gesamtdepot vom lokalen Python-Tracker
static const char* T_B_PERFORMANCE = "haus/etf/depot_b/performance";
static const char* T_GES_DEPOTWERT = "haus/etf/gesamt/depotwert";
static const char* T_GES_GEWINN = "haus/etf/gesamt/gewinn";
static const char* T_GES_PERFORMANCE = "haus/etf/gesamt/performance";
static const char* T_GES_TAG = "haus/etf/gesamt/tag";
static const char* T_GES_30D = "haus/etf/gesamt/30d";
static const char* T_GES_SEIT = "haus/etf/gesamt/gewinn_seit_beginn"; // Plus seit Beginn (gesamt)
static const char* T_GES_B_SEIT = "haus/etf/gesamt/b_seit_beginn";   // Plus seit Beginn Depot B
static const char* T_GES_A_SEIT = "haus/etf/gesamt/a_seit_beginn";   // Plus seit Beginn Depot A
static const char* T_GES_60D = "haus/etf/gesamt/60d";                  // Verlauf Plus seit Beginn, 2 Monate (EUR)
static const char* T_GES_90D = "haus/etf/gesamt/90d";                  // Verlauf Plus seit Beginn, 3 Monate (EUR)
static const char* T_GES_F_SEIT = "haus/etf/gesamt/f_seit_beginn";   // Plus seit Beginn Fonds
// Vom Mac (Schreibtisch-Widget / Befehl "Finanzen"), 09.12.2026
static const char* T_LERN = "haus/lern/timer";        // retained: a,l,FACH,ts,rest_s,ziel_min,heute_min,woche_min,wziel_min,wsoll_min
static const char* T_GESUND = "haus/gesund/score";    // retained: score,score7,schlaf_min,ts
static const char* T_ANZ_DEPOT = "haus/anzeige/depot"; // nicht retained: Sekunden, so lange die Depotseite zeigen
// Pause-Status: bei welchem Wert gilt "pausiert"? (OLED komplett aus)
// Adafruit-Schalter: 1 = "aktiv", 0 = "stopp" -> Pause bei 0
constexpr int PAUSE_AKTIV_WERT = 0;
// Nachtlicht (PIR + LED)
constexpr int ZIEL_HELLIGKEIT = 35;
constexpr unsigned long NACHLEUCHT_DAUER = 2UL * 60UL * 1000UL;
constexpr unsigned long FADE_SCHRITT_MS = 15;
constexpr float DUNKEL_SCHWELLE = 2.0f;
constexpr float HELL_SCHWELLE = 10.0f;
// Messen / Senden
constexpr unsigned long SENSOR_INTERVALL = 5000; // SCD41 liefert alle 5
// s
constexpr unsigned long PUBLISH_INTERVALL = 60000; // Mittelwert ueber 60 s,
// dann senden (lokal + Adafruit IO)
constexpr unsigned long LICHT_INTERVALL = 1000; // BH1750
// Adafruit IO (Free: ~30 Datenpunkte/min): 5 Werte pro Minute + Regen alle 10 min
// Glaettung: gleitender Mittelwert ueber so viele Minuten
constexpr int GLATT_TEMP_MIN = 15;
constexpr int GLATT_FEUCHTE_MIN = 15;
constexpr int GLATT_CO2_MIN = 5;
constexpr int GLATT_LICHT_MIN = 5;
constexpr int GLATT_LAUT_MIN = 5;
// Daten-Gueltigkeit
constexpr unsigned long AUSSEN_TIMEOUT = 65UL * 60UL * 1000UL; // 09.12.2026: Aussen-ESP sendet nur noch alle 30 min (Deep Sleep) //
// Aussenwerte 30 min gueltig
constexpr unsigned long RETAINED_FENSTER_MS = 2500; // Nachrichten so
// kurz nach Subscribe gelten als retained
constexpr unsigned long RETAINED_ANNAHME_ALTER = 15UL * 60UL * 1000UL; // 09.12.2026: im Schnitt 15 min alt (Sendetakt 30 min) //
// ... und werden als 5 min alt gewertet
constexpr unsigned long INNEN_TIMEOUT = 2UL * 60UL * 1000UL;
constexpr unsigned long WETTER_INTERVALL = 10UL * 60UL * 1000UL;
constexpr unsigned long WETTER_RETRY = 60UL * 1000UL;
constexpr unsigned long WETTER_MAX_ALTER = 3UL * 60UL * 60UL * 1000UL;
// Verlauf: 96 Punkte im Abstand von 5 min = 8 h
constexpr int VERLAUF_PUNKTE = 96;
constexpr unsigned long VERLAUF_INTERVALL = 5UL * 60UL * 1000UL;
constexpr unsigned long VERLAUF_STUNDEN = (VERLAUF_PUNKTE *
VERLAUF_INTERVALL) / 3600000UL;
// ---- Schlafmodus des Displays ----
constexpr int SCHLAF_START_STUNDE = 21; // ab 21:00 ...
constexpr int SCHLAF_ENDE_STUNDE = 8; // ... bis 08:00
constexpr uint8_t OLED_KONTRAST_HELL = 0xCF; // normal
// (Adafruit-Standard)
constexpr uint8_t OLED_KONTRAST_NACHT = 1; // nachts niedrigste
// Helligkeitsstufe
constexpr bool NACHT_ROTATION = true; // true: Seiten schalten auch im Schlafmodus durch (02.12.2026)
constexpr bool NACHT_NUR_UHR = false; // true: im Schlafmodus grosse Uhr
// statt HOME
constexpr bool NACHT_DISPLAY_AUS = false; // 02.12.2026: nachts AN (gedimmt); aus nur per Pause (Adafruit IO / Taster lang); true = nachts aus, PIR weckt das
// OLED auf Kontrast 1
// Zimmerlicht-Erkennung per BH1750 (Lux am Sensor). Per Serial
// pruefbar: "[licht] ..."
constexpr float DISPLAY_LICHT_AN_LUX = 12.0f; // darueber = Zimmerlicht
// an
constexpr float DISPLAY_LICHT_AUS_LUX = 6.0f; // darunter = Zimmerlicht
// aus
constexpr unsigned long LICHT_AN_ENTPRELL = 1000; // Licht muss 1 s an
// sein -> hell
constexpr unsigned long LICHT_AUS_ENTPRELL = 4000; // Licht muss 4 s aus
// sein -> dimmen
constexpr unsigned long KONTRAST_SCHRITT_MS = 15; // sanftes
// Auf-/Abblenden
constexpr int KONTRAST_SCHRITT = 8;
constexpr unsigned long NACHT_BEWEGUNG_DAUER = 2UL * 60UL * 1000UL; //
// PIR: Display 2 min auf niedrigster Stufe
constexpr unsigned long NACHT_PEEK = 2UL * 60UL * 1000UL; // Taster im
// Schlafmodus: 2 min hell
// Display / Rotation
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
constexpr unsigned long DWELL_HOME = 20000; // HOME bleibt 20 s
constexpr unsigned long DWELL_WETTER = 10000;
constexpr unsigned long DWELL_NEBEN = 5000; // Raumklima bleibt 5 s
constexpr unsigned long DWELL_DEPOT = 8000; // Gesamtdepot bleibt 8 s
constexpr unsigned long MANUELL_DAUER = 25000; // nach Tastendruck so
// lange keine Auto-Rotation
constexpr unsigned long MODAL_DAUER = 7000; // Vollbild-Warnung
constexpr unsigned long TAKEOVER_COOLDOWN = 20UL * 60UL * 1000UL;
constexpr unsigned long BANNER_WECHSEL = 3000;
constexpr unsigned long LANGER_DRUCK_MS = 800;
constexpr int WETTER_TAGE = 3;
constexpr float RAUMKLIMA_GLAETTUNG = 0.08f; // pro neuer 5-s-Messung
constexpr uint16_t FG = SSD1306_WHITE;
constexpr uint16_t BG = SSD1306_BLACK;
//
// ============================================================================
// Typen
//
// ============================================================================
struct Hazard {
bool on = false;
float val = NAN;
float val2 = NAN;
int8_t inH = 0; // in wie vielen Stunden (0 = jetzt)
int8_t hour = 0; // Uhrzeit (Stunde) des ersten Auftretens
};
struct TagWetter {
float tmin = NAN, tmax = NAN, regen = NAN, niederschlag = NAN;
int code = -1;
char datum[11] = "";
};
struct WetterDaten {
bool gueltig = false;
float temp = NAN, wind = NAN, boee = NAN, regenJetzt = NAN;
int code = -1;
TagWetter tag[WETTER_TAGE];
Hazard haFrost, haGlaette, haRegen, haGewitter, haWind, haSchnee,
haHitze;
};
struct PubMsg {
char localTopic[28];
char aioKey[40];
char payload[16];
bool local;
bool aio;
};
// Mittelwert ueber ein Zeitfenster (Summe + Anzahl)
struct Mittel {
double summe = 0;
uint32_t n = 0;
void add(float v) {
if (!isnan(v)) {
summe += v;
n++;
}
}
float wert() const { return n ? (float)(summe / n) : NAN; }
void reset() {
summe = 0;
n = 0;
}
};
// Gleitender Mittelwert ueber die letzten N Minuten (aus den 1-min-Mittelwerten)
template <int N>
struct Gleitend {
float w[N];
int kopf = 0;
int anzahl = 0;
// neuen 1-min-Wert aufnehmen; liefert den geglaetteten Wert
// (NAN, wenn in dieser Minute nichts gemessen wurde -> dann wird nichts gesendet)
float add(float v) {
if (isnan(v)) return NAN;
w[kopf] = v;
kopf = (kopf + 1) % N;
if (anzahl < N) anzahl++;
double s = 0;
for (int i = 0; i < anzahl; i++) s += w[i];
return (float)(s / anzahl);
}
};
//
// ============================================================================
// Globale Objekte / gemeinsamer Zustand
//
// ============================================================================
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire,
OLED_RESET);
SensirionI2cScd4x scd4x;
BH1750 lightMeter;
WiFiClient localWifiClient;
PubSubClient localClient(localWifiClient);
WiFiClient aioWifiClient;
PubSubClient aioClient(aioWifiClient);
SemaphoreHandle_t dataMutex;
QueueHandle_t pubQueue;
portMUX_TYPE micMux = portMUX_INITIALIZER_UNLOCKED;
// Von netTask geschrieben, von loop() gelesen
volatile float aussenTemp = NAN;
volatile float aussenFeuchte = NAN;
volatile unsigned long aussenTempMs = 0; // Zeitstempel (millis) des
// Werts, 0 = nie
volatile unsigned long aussenFeuchteMs = 0;
// 09.12.2026: Messzeit der Aussenwerte (Unix-Zeit). Sie kommen auf zwei Wegen:
// Mac-Broker (alle 10 min) und Adafruit IO (alle 30 min, mit created_at).
// Es gewinnt immer der neuere Wert.
volatile long aussenTempZeit = 0;
volatile long aussenFeuchteZeit = 0;
volatile int aussenStatus = 0; // 0 = unbekannt, 1 = online, -1 =
// offline (Last Will)
volatile unsigned long localSubscribeMs = 0; // Zeitpunkt des letzten
// Subscribe (zur Retained-Erkennung)
volatile int pauseStatus = 1; // Start: aktiv, echter Wert kommt per /get von Adafruit
volatile bool pausePublishRequest = false;
volatile bool pauseLokalRequest = true; // Pause-Status an den lokalen Broker (fuer die Rollos)
volatile bool wifiVerbunden = false;
volatile int wifiRssi = -100;
volatile bool localMqttOk = false;
volatile bool aioMqttOk = false;
// ETF-Depotdaten
volatile float etfDepotwert = NAN;
volatile float etfEinstand = NAN;
volatile float etfGewinn = NAN;
volatile float etfPerformance = NAN;
volatile float etf1Perf = NAN;
volatile float etf2Perf = NAN;
volatile float etf3Perf = NAN;
volatile bool etfGueltig = false;
float etfPerf30[30] = {};
int etfPerf30N = 0;
// Gesamtdepot (Depot A + Depot B)
volatile float bPerformance = NAN;
volatile float gesDepotwert = NAN;
volatile float gesGewinn = NAN;
volatile float gesPerformance = NAN;
volatile float gesTag = NAN;
volatile bool gesGueltig = false;
float gesPerf30[30] = {};
volatile int gesPerf30N = 0;
// Plus seit Beginn (Wert - Einzahlungen) und 2-Monats-Verlauf in EUR
volatile float gesSeitBeginn = NAN;
volatile float bSeitBeginn = NAN;
volatile float aSeitBeginn = NAN;
volatile float fSeitBeginn = NAN;
volatile bool gesHat90 = false; // sobald 90d da ist, 60d ignorieren
constexpr int VERLAUF_MAX = 100;
float gesVerlauf[VERLAUF_MAX] = {};
volatile int gesVerlaufN = 0;
// Lerntimer und Gesundheits-Score vom Mac (Net-Task schreibt, UI liest; geschuetzt durch macMux)
struct LernDaten {
bool gueltig = false;
bool aktiv = false, laeuft = false;
char fach[12] = "";
long ts = 0;       // Unix-Zeit beim Senden
long rest = 0;     // Restsekunden beim Senden (negativ = Ziel ueberschritten)
int ziel = 0;      // Ziel der Einheit in min
int heute = 0;     // Lernminuten heute beim Senden
int woche = 0;     // Lernminuten diese Woche beim Senden
int wZiel = 0;     // Wochenziel in min
int wSoll = 0;     // Soll bis jetzt in min
};
struct GesundDaten {
bool gueltig = false;
int score = -1, score7 = -1, schlafMin = -1;
long ts = 0;
};
portMUX_TYPE macMux = portMUX_INITIALIZER_UNLOCKED;
LernDaten lernShared;
GesundDaten gesundShared;
volatile int depotAnfrageSek = 0; // > 0: Depotseite so viele Sekunden zeigen
WetterDaten wetterShared; // geschuetzt durch dataMutex
volatile uint32_t wetterVersion = 0;
// Von micTask geschrieben
volatile float micSumme = 0;
volatile int micAnzahl = 0;
// Software-Watchdog
esp_timer_handle_t watchdogTimer;
volatile bool wdUi = true;
volatile bool wdNet = true;
// ---- UI-seitiger Zustand (nur loop()) ----
unsigned long gJetzt = 0;
struct tm tmNow;
bool zeitOk = false;
uint32_t sekTick = 0;
float letzterCO2 = 0, letzteTemp = 0, letzteFeuchte = 0, letzteLux = 0;
bool luxGueltig = false;
bool innenGueltig = false;
unsigned long letzteInnenMs = 0;
float scoreGlatt = NAN;
float subCO2 = 0, subTemp = 0, subRH = 0;
bool istDunkel = false; // fuers Nachtlicht (LED), eigene Schwellen
bool warVorherDunkel = false;
int aktuelleHelligkeit = 0;
unsigned long letzteBewegung = 0;
bool jemalsBewegungErkannt = false;
unsigned long letzterFadeSchritt = 0;
// Zimmerlicht fuer die Display-Helligkeit (eigene Schwellen +
// Entprellung)
bool lichtRohAn = true;
unsigned long lichtRohSeit = 0;
bool zimmerLichtAn = true;
unsigned long nachtBewegungBis = 0;
unsigned long letzterWarnBlinkSlot = 0;
unsigned long letzteSensorAbfrage = 0;
unsigned long letzterPublish = 0;
unsigned long letzteLichtMessung = 0;
unsigned long letzterVerlaufMs = 0;
// Mittelwerte: fuers Senden (60 s) und fuer die Verlauf-Seite (5 min)
Mittel mPubCO2, mPubTemp, mPubRH, mPubLux;
Mittel mVerlCO2, mVerlTemp, mVerlRH;
Gleitend<GLATT_TEMP_MIN> gTemp;
Gleitend<GLATT_FEUCHTE_MIN> gFeuchte;
Gleitend<GLATT_CO2_MIN> gCo2;
Gleitend<GLATT_LICHT_MIN> gLicht;
Gleitend<GLATT_LAUT_MIN> gLaut;
// Verlauf (Ringpuffer; alle Reihen werden gemeinsam fortgeschrieben)
float histTempI[VERLAUF_PUNKTE], histTempA[VERLAUF_PUNKTE];
float histRhI[VERLAUF_PUNKTE], histRhA[VERLAUF_PUNKTE];
float histCo2[VERLAUF_PUNKTE];
int verlaufAnzahl = 0;
int verlaufKopf = 0;
WetterDaten wetter;
uint32_t wetterVersionUI = 0;
unsigned long wetterStandMs = 0;
bool wetterFrisch = false;
// Taster
bool tasterRoh = false, tasterStabil = false, langGefeuert = false;
unsigned long tasterRohMs = 0, tasterDownMs = 0;
// Display-Zustand
enum Seite : uint8_t { S_HOME, S_WETTER, S_TREND, S_LUFT, S_DEPOT, S_LERN };
// 09.12.2026: Depot nicht mehr in der Rotation, nur noch auf Abruf (Befehl "Finanzen" am Mac)
const Seite ROTATION[] = { S_HOME, S_WETTER, S_LUFT };
constexpr int ROTATION_N = sizeof(ROTATION) / sizeof(ROTATION[0]);
Seite aktSeite = S_HOME;
int rotIdx = 0;
unsigned long seiteSeit = 0;
unsigned long manuellBis = 0;
bool nachtmodus = false; // Schlafmodus aktiv (21:00-08:00 + Zimmerlicht
// aus)
unsigned long nachtPeekBis = 0;
bool oledAn = true; // Display-Controller an/aus
uint8_t kontrastIst = OLED_KONTRAST_HELL;
unsigned long letzterKontrastSchritt = 0;
int OX = 0, OY = 0; // Pixel-Shift gegen Einbrennen
bool dirty = true;
uint32_t letzterTick = 0xFFFFFFFF;
unsigned long letzterRender = 0;
unsigned long letzterBannerSlot = 0;
// Seitenwechsel-Animation
uint8_t altBuf[SCREEN_WIDTH * SCREEN_HEIGHT / 8];
uint8_t neuBuf[SCREEN_WIDTH * SCREEN_HEIGHT / 8];
bool uebergangAktiv = false;
int uebergangSchritt = 0;
unsigned long uebergangLetzt = 0;
const uint8_t UEBERGANG_X[] = { 18, 40, 64, 88, 108, 122, 128 };
constexpr int UEBERGANG_N = sizeof(UEBERGANG_X) /
sizeof(UEBERGANG_X[0]);
//
// ============================================================================
// Warnungen (Alerts)
//
// ============================================================================
enum AlertId : uint8_t {
// Stufe 3: Banner + einmalig Vollbild
A_CO2_HIGH, A_RH_MOLD, A_GEWITTER, A_GLAETTE,
// Stufe 2: Banner
A_CO2_MID, A_RH_HIGH, A_COLD, A_HOT_IN, A_FROST, A_WIND, A_REGEN,
A_SCHNEE, A_HITZE_OUT,
A_COUNT
};
struct Alert {
uint8_t id;
uint8_t stufe;
char head[14];
char kurz[12];
char value[28];
char hint[26];
};
Alert alerts[A_COUNT];
int alertCount = 0;
bool alertAktiv[A_COUNT];
unsigned long alertTakeoverMs[A_COUNT];
int modalId = -1;
unsigned long modalStart = 0;
unsigned long letzteAlertPruefung = 0;
//
// ============================================================================
// Allgemeine Helfer
//
// ============================================================================
static const char* const WOCHENTAG[7] = { "So", "Mo", "Di", "Mi", "Do",
"Fr", "Sa" };
int wochentagAusDatum(int y, int m, int d) { // 0 = Sonntag
static const int t[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
if (m < 3) y -= 1;
return (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;
}
void queuePublish(const char* localTopic, const char* aioKey, float v,
bool local = true, bool aio = true) {
if (isnan(v)) return;
PubMsg m;
memset(&m, 0, sizeof(m));
if (localTopic) strlcpy(m.localTopic, localTopic, sizeof(m.localTopic));
if (aioKey) strlcpy(m.aioKey, aioKey, sizeof(m.aioKey));
dtostrf(v, 1, 2, m.payload);
m.local = local && localTopic;
m.aio = aio && aioKey;
xQueueSend(pubQueue, &m, 0); // wenn voll: verwerfen, nie blockieren
}
void watchdogCheck(void* arg) {
if (!wdUi || !wdNet) {
Serial.printf("Watchdog: ui=%d net=%d -> Neustart\n", (int)wdUi,
(int)wdNet);
Serial.flush();
esp_restart();
}
wdUi = false;
wdNet = false;
}
//
// ============================================================================
// Netzwerk-Task (Core 0): WLAN, NTP, MQTT, Wetter
//
// ============================================================================
// MQTT: Gesamtdepot-Werte (haus/etf/depot_b/+ und haus/etf/gesamt/+)
bool istDepotTopic(const char* topic) {
return strncmp(topic, "haus/etf/depot_b/", 17) == 0 ||
strncmp(topic, "haus/etf/gesamt/", 16) == 0;
}
void depotNachricht(const char* topic, const byte* payload, unsigned int length) {
char buf[1100];
unsigned int n = length < sizeof(buf) - 1 ? length : sizeof(buf) - 1;
memcpy(buf, payload, n);
buf[n] = 0;
if (strcmp(topic, T_GES_30D) == 0) {
float tmp[30];
int k = 0;
char* tok = strtok(buf, ",");
while (tok && k < 30) {
char* endp = nullptr;
float v = strtof(tok, &endp);
if (endp != tok && isfinite(v)) tmp[k++] = v;
tok = strtok(nullptr, ",");
}
memcpy(gesPerf30, tmp, sizeof(float) * k);
gesPerf30N = k;
Serial.printf("MQTT Gesamtdepot: 30-Tage-Verlauf %d Punkte\n", k);
} else if (strcmp(topic, T_GES_90D) == 0 || (strcmp(topic, T_GES_60D) == 0 && !gesHat90)) {
float tmp[VERLAUF_MAX];
int k = 0;
char* tok = strtok(buf, ",");
while (tok && k < VERLAUF_MAX) {
char* endp = nullptr;
float v = strtof(tok, &endp);
if (endp != tok && isfinite(v)) tmp[k++] = v;
tok = strtok(nullptr, ",");
}
memcpy(gesVerlauf, tmp, sizeof(float) * k);
gesVerlaufN = k;
if (strcmp(topic, T_GES_90D) == 0) gesHat90 = true;
Serial.printf("MQTT Gesamtdepot: Verlauf %s %d Punkte\n", topic, k);
} else {
char* endp = nullptr;
float v = strtof(buf, &endp);
if (endp == buf) return;
if (strcmp(topic, T_B_PERFORMANCE) == 0) bPerformance = v;
else if (strcmp(topic, T_GES_DEPOTWERT) == 0) gesDepotwert = v;
else if (strcmp(topic, T_GES_GEWINN) == 0) gesGewinn = v;
else if (strcmp(topic, T_GES_PERFORMANCE) == 0) gesPerformance = v;
else if (strcmp(topic, T_GES_TAG) == 0) gesTag = v;
else if (strcmp(topic, T_GES_SEIT) == 0) gesSeitBeginn = v;
else if (strcmp(topic, T_GES_B_SEIT) == 0) bSeitBeginn = v;
else if (strcmp(topic, T_GES_A_SEIT) == 0) aSeitBeginn = v;
else if (strcmp(topic, T_GES_F_SEIT) == 0) fSeitBeginn = v;
else return; // andere Werte (z. B. Einstand) werden nicht angezeigt
Serial.printf("MQTT Gesamtdepot: %s = %.2f\n", topic, v);
}
if (!isnan(gesDepotwert) && !isnan(gesPerformance)) gesGueltig = true;
dirty = true;
}
// "2026-12-09T12:25:00Z" -> Unix-Zeit (UTC), 0 bei Fehler
long isoNachUnix(const char* s) {
int y, mo, d, h, mi, se;
if (!s || sscanf(s, "%d-%d-%dT%d:%d:%d", &y, &mo, &d, &h, &mi, &se) != 6) return 0;
y -= mo <= 2;                                   // Tage seit 1970 (Algorithmus von H. Hinnant)
long era = (y >= 0 ? y : y - 399) / 400;
long yoe = y - era * 400;
long doy = (153L * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
long tage = era * 146097 + doe - 719468;
return tage * 86400L + h * 3600L + mi * 60L + se;
}
// Neuen Aussenwert uebernehmen, wenn er nicht aelter ist als der vorhandene.
// zeit = Messzeit (Unix); 0 = unbekannt (nur nehmen, wenn noch nichts Brauchbares da ist)
void aussenWertSetzen(bool istTemp, float wert, long zeit, const char* quelle) {
if (!isfinite(wert)) return;
long jetztS = (long)time(nullptr);
bool uhr = jetztS > 1700000000;
volatile long& bisher = istTemp ? aussenTempZeit : aussenFeuchteZeit;
volatile unsigned long& ms = istTemp ? aussenTempMs : aussenFeuchteMs;
if (zeit == 0) {                                // Alter unbekannt (z. B. /get von Adafruit)
bool frisch = ms != 0 && (long)(millis() - ms) < (long)AUSSEN_TIMEOUT;
if (frisch) return;                           // vorhandener Wert ist brauchbar -> behalten
zeit = uhr ? jetztS - 30L * 60L : 0;          // vorsichtig als 30 min alt werten
} else if (uhr && bisher != 0 && zeit < bisher) {
return;                                       // aelter als das, was schon da ist
}
long alterS = (uhr && zeit) ? max(0L, jetztS - zeit) : 0;
unsigned long stempel = millis() - (unsigned long)alterS * 1000UL;
if (stempel == 0) stempel = 1;
if (istTemp) aussenTemp = wert; else aussenFeuchte = wert;
ms = stempel;
bisher = zeit;
Serial.printf("Aussen %s = %.2f von %s (%ld min alt)\n", istTemp ? "Temp" : "Feuchte", wert, quelle, alterS / 60);
}
// Felder einer Komma-Liste lesen (leere Felder bleiben leer)
int kommaFelder(char* buf, char** felder, int maxN) {
int n = 0;
char* p = buf;
while (n < maxN) {
felder[n++] = p;
char* k = strchr(p, ',');
if (!k) break;
*k = 0;
p = k + 1;
}
return n;
}
void macNachricht(const char* topic, const byte* payload, unsigned int length) {
char buf[128];
unsigned int n = length < sizeof(buf) - 1 ? length : sizeof(buf) - 1;
memcpy(buf, payload, n);
buf[n] = 0;
if (strcmp(topic, T_ANZ_DEPOT) == 0) {
int sek = atoi(buf);
if (sek <= 0) sek = 30;
depotAnfrageSek = constrain(sek, 5, 300);
Serial.printf("MQTT: Depot fuer %d s zeigen\n", (int)depotAnfrageSek);
return;
}
char* f[12];
int k = kommaFelder(buf, f, 12);
if (strcmp(topic, T_LERN) == 0) {
LernDaten d;
if (k >= 1) d.aktiv = atoi(f[0]) == 1;
if (d.aktiv && k >= 10) {
d.laeuft = atoi(f[1]) == 1;
strlcpy(d.fach, f[2], sizeof(d.fach));
d.ts = atol(f[3]);
d.rest = atol(f[4]);
d.ziel = atoi(f[5]);
d.heute = atoi(f[6]);
d.woche = atoi(f[7]);
d.wZiel = atoi(f[8]);
d.wSoll = atoi(f[9]);
}
d.gueltig = k >= 1;
taskENTER_CRITICAL(&macMux);
lernShared = d;
taskEXIT_CRITICAL(&macMux);
Serial.printf("MQTT Lerntimer: aktiv=%d laeuft=%d %s rest=%ld s\n", (int)d.aktiv, (int)d.laeuft, d.fach, d.rest);
} else if (strcmp(topic, T_GESUND) == 0 && k >= 4) {
GesundDaten g;
g.score = atoi(f[0]);
g.score7 = atoi(f[1]);
g.schlafMin = atoi(f[2]);
g.ts = atol(f[3]);
g.gueltig = g.score >= 0;
taskENTER_CRITICAL(&macMux);
gesundShared = g;
taskEXIT_CRITICAL(&macMux);
Serial.printf("MQTT Gesundheit: %d (7T %d)\n", g.score, g.score7);
}
dirty = true;
}
void localCallback(char* topic, byte* payload, unsigned int length) {
if (strcmp(topic, T_LERN) == 0 || strcmp(topic, T_GESUND) == 0 || strcmp(topic, T_ANZ_DEPOT) == 0) {
macNachricht(topic, payload, length);
return;
}
if (istDepotTopic(topic)) {
depotNachricht(topic, payload, length);
return;
}
unsigned long jetzt = millis();

if (strcmp(topic, T_ETF_30D) == 0) {
 char buf[300];
 unsigned int n = length < sizeof(buf) - 1 ? length : sizeof(buf) - 1;
 memcpy(buf, payload, n);
 buf[n] = 0;
 etfPerf30N = 0;
 char* tok = strtok(buf, ",");
 while (tok && etfPerf30N < 30) {
 char* endp = nullptr;
 float v = strtof(tok, &endp);
 if (endp != tok && isfinite(v)) etfPerf30[etfPerf30N++] = v;
 tok = strtok(nullptr, ",");
 }
 dirty = true;
 Serial.printf("MQTT ETF: 30-Tage-Verlauf %d Punkte\n", etfPerf30N);
 return;
}

if (strcmp(topic, T_ETF_DEPOTWERT) == 0 || strcmp(topic, T_ETF_EINSTANTD) == 0 ||
 strcmp(topic, T_ETF_GEWINN) == 0 || strcmp(topic, T_ETF_PERFORMANCE) == 0 ||
 strcmp(topic, T_ETF1_PERF) == 0 || strcmp(topic, T_ETF2_PERF) == 0 ||
 strcmp(topic, T_ETF3_PERF) == 0) {
 char buf[24];
 unsigned int n = length < sizeof(buf) - 1 ? length : sizeof(buf) - 1;
 memcpy(buf, payload, n);
 buf[n] = 0;
 float v = strtof(buf, nullptr);
 if (strcmp(topic, T_ETF_DEPOTWERT) == 0) etfDepotwert = v;
 else if (strcmp(topic, T_ETF_EINSTANTD) == 0) etfEinstand = v;
 else if (strcmp(topic, T_ETF_GEWINN) == 0) etfGewinn = v;
 else if (strcmp(topic, T_ETF_PERFORMANCE) == 0) etfPerformance = v;
 else if (strcmp(topic, T_ETF1_PERF) == 0) etf1Perf = v;
 else if (strcmp(topic, T_ETF2_PERF) == 0) etf2Perf = v;
 else if (strcmp(topic, T_ETF3_PERF) == 0) etf3Perf = v;
 Serial.printf("MQTT ETF: %s = %.2f\n", topic, v);
 if (!isnan(etfDepotwert) && !isnan(etfPerformance)) etfGueltig = true;
 dirty = true;
 return;
}

char buf[16];
unsigned int n = length < 15 ? length : 15;
memcpy(buf, payload, n);
buf[n] = 0;
// Lebenszeichen des Aussen-ESP (Last Will)
if (strcmp(topic, T_AUSSEN_STATUS) == 0) {
if (strncmp(buf, "offline", 7) == 0) {
aussenStatus = -1;
Serial.println("MQTT: Aussen-ESP OFFLINE -> Aussenwerte ungueltig");
} else if (strncmp(buf, "online", 6) == 0) {
aussenStatus = 1;
Serial.println("MQTT: Aussen-ESP online");
}
return;
}
// Direkt nach dem Subscribe liefert der Broker retained Werte. Ihr
// Alter ist unbekannt:
// wir werten sie als "hoechstens 5 min alt" (Sendeintervall) statt als
// brandneu.
bool retainedVerdacht = (jetzt - localSubscribeMs) <
RETAINED_FENSTER_MS;
unsigned long stempel = retainedVerdacht ? (jetzt -
RETAINED_ANNAHME_ALTER) : jetzt;
if (stempel == 0) stempel = 1;
float wert = strtof(buf, nullptr);
// Messzeit schaetzen: der 10-min-Wert stammt im Schnitt aus der Mitte des Blocks (~5 min alt),
// retained Werte direkt nach dem Verbinden koennen aelter sein
long jetztS = (long)time(nullptr);
long zeit = jetztS > 1700000000 ? jetztS - (long)((jetzt - stempel) / 1000UL) - 300L : 0;
if (strcmp(topic, T_AUSSEN_TEMP) == 0) aussenWertSetzen(true, wert, zeit, "Mac");
else if (strcmp(topic, T_AUSSEN_FEUCHTE) == 0) aussenWertSetzen(false, wert, zeit, "Mac");
else return;
Serial.printf("MQTT lokal: %s = %.1f%s\n", topic, wert,
retainedVerdacht ? " (retained?)" : "");
}
void aioCallback(char* topic, byte* payload, unsigned int length) {
// Aussenwerte ueber Adafruit (Ersatz, wenn der Mac aus ist)
bool aTemp = strstr(topic, "/feeds/temp-aussen") != nullptr;
bool aFeuchte = strstr(topic, "/feeds/feuchte-aussen") != nullptr;
if (aTemp || aFeuchte) {
char buf[700];
unsigned int n = length < sizeof(buf) - 1 ? length : sizeof(buf) - 1;
memcpy(buf, payload, n);
buf[n] = 0;
size_t tl = strlen(topic);
if (tl > 5 && strcmp(topic + tl - 5, "/json") == 0) {   // mit Zeitstempel
JsonDocument d;
if (deserializeJson(d, buf)) return;
const char* v = d["value"] | (const char*)nullptr;
const char* c = d["created_at"] | (const char*)nullptr;
if (!v) return;
aussenWertSetzen(aTemp, strtof(v, nullptr), isoNachUnix(c), "Adafruit");
} else {                                       // nur Wert (z. B. Antwort auf /get)
aussenWertSetzen(aTemp, strtof(buf, nullptr), 0, "Adafruit/get");
}
dirty = true;
return;
}
char buf[8];
unsigned int n = length < 7 ? length : 7;
memcpy(buf, payload, n);
buf[n] = 0;
pauseStatus = atoi(buf);
pauseLokalRequest = true;
Serial.printf("Pause-Status per Adafruit: %d\n", (int)pauseStatus);
}
void hazardMark(Hazard& h, float v, float v2, int inH, int hour, bool
minimum) {
if (!h.on) {
h.on = true;
h.val = v;
h.val2 = v2;
h.inH = (int8_t)inH;
h.hour = (int8_t)hour;
return;
}
if (minimum) {
if (v < h.val) h.val = v;
} else {
if (v > h.val) h.val = v;
}
if (!isnan(v2) && (isnan(h.val2) || v2 > h.val2)) h.val2 = v2;
}
bool holeWetter() {
if (WiFi.status() != WL_CONNECTED) return false;
time_t nowT = time(nullptr);
if (nowT < 1700000000) return false; // ohne gueltige Uhrzeit keine
// Stundenzuordnung
WiFiClientSecure client;
client.setInsecure();
HTTPClient http;
http.setConnectTimeout(5000);
http.setTimeout(8000);
http.useHTTP10(true); // kein Chunked-Encoding -> direkt aus dem Stream
// parsen
static const char* url =
"https://api.open-meteo.com/v1/forecast?latitude=" WETTER_LAT "&longitude=" WETTER_LON
"&current=temperature_2m,weather_code,wind_speed_10m,wind_gusts_10m"
"&hourly=temperature_2m,precipitation_probability,precipitation,rain,snowfall,weather_code,wind_speed_10m,wind_gusts_10m"
"&daily=temperature_2m_min,temperature_2m_max,precipitation_probability_max,precipitation_sum,weather_code"
"&forecast_days=3&timezone=Europe%2FBerlin";
if (!http.begin(client, url)) return false;
int code = http.GET();
if (code != 200) {
Serial.printf("Wetterabfrage fehlgeschlagen, HTTP %d\n", code);
http.end();
return false;
}
JsonDocument filter;
filter["current"]["temperature_2m"] = true;
filter["current"]["weather_code"] = true;
filter["current"]["wind_speed_10m"] = true;
filter["current"]["wind_gusts_10m"] = true;
const char* hk[] = { "time", "temperature_2m",
"precipitation_probability", "precipitation", "rain",
"snowfall", "weather_code", "wind_speed_10m", "wind_gusts_10m" };
for (const char* k : hk) filter["hourly"][k] = true;
const char* dk[] = { "time", "temperature_2m_min", "temperature_2m_max",
"precipitation_probability_max",
"precipitation_sum", "weather_code" };
for (const char* k : dk) filter["daily"][k] = true;
JsonDocument doc;
DeserializationError err = deserializeJson(doc, http.getStream(),
DeserializationOption::Filter(filter));
http.end();
if (err) {
Serial.printf("Wetter-JSON Fehler: %s\n", err.c_str());
return false;
}
WetterDaten w;
w.temp = doc["current"]["temperature_2m"] | NAN;
w.wind = doc["current"]["wind_speed_10m"] | NAN;
w.boee = doc["current"]["wind_gusts_10m"] | NAN;
w.code = doc["current"]["weather_code"] | -1;
// Tagesvorhersage
JsonArray tage = doc["daily"]["time"];
JsonArray tmin = doc["daily"]["temperature_2m_min"];
JsonArray tmax = doc["daily"]["temperature_2m_max"];
JsonArray regen = doc["daily"]["precipitation_probability_max"];
JsonArray nied = doc["daily"]["precipitation_sum"];
JsonArray codes = doc["daily"]["weather_code"];
int n = min((int)tage.size(), WETTER_TAGE);
for (int i = 0; i < n; i++) {
const char* d = tage[i].as<const char*>();
if (d) strlcpy(w.tag[i].datum, d, sizeof(w.tag[i].datum));
w.tag[i].tmin = tmin[i] | NAN;
w.tag[i].tmax = tmax[i] | NAN;
w.tag[i].regen = regen[i] | NAN;
w.tag[i].niederschlag = nied[i] | NAN;
w.tag[i].code = codes[i] | -1;
}
// Stundenwerte: naechste 24 Stunden auf Gefahren pruefen
JsonArray hzeit = doc["hourly"]["time"];
JsonArray htemp = doc["hourly"]["temperature_2m"];
JsonArray hprob = doc["hourly"]["precipitation_probability"];
JsonArray hprec = doc["hourly"]["precipitation"];
JsonArray hrain = doc["hourly"]["rain"];
JsonArray hsnow = doc["hourly"]["snowfall"];
JsonArray hcode = doc["hourly"]["weather_code"];
JsonArray hwind = doc["hourly"]["wind_speed_10m"];
JsonArray hgust = doc["hourly"]["wind_gusts_10m"];
struct tm nt;
localtime_r(&nowT, &nt);
char jetztStunde[20];
strftime(jetztStunde, sizeof(jetztStunde), "%Y-%m-%dT%H:00", &nt);
int startIndex = 0;
for (size_t i = 0; i < hzeit.size(); i++) {
const char* ts = hzeit[i].as<const char*>();
if (ts && strcmp(ts, jetztStunde) >= 0) {
startIndex = (int)i;
break;
}
}
w.regenJetzt = hprob[startIndex] | NAN;
int ende = min((int)hzeit.size(), startIndex + 24);
for (int i = startIndex; i < ende; i++) {
float t = htemp[i] | NAN;
float p = hprob[i] | 0.0f;
float mm = hprec[i] | 0.0f;
float rain = hrain[i] | 0.0f;
float snow = hsnow[i] | 0.0f;
int c = hcode[i] | -1;
float wind = hwind[i] | 0.0f;
float gust = hgust[i] | 0.0f;
const char* ts = hzeit[i].as<const char*>();
int hour = (ts && strlen(ts) >= 13) ? atoi(ts + 11) : 0;
int inH = i - startIndex;
if (!isnan(t) && t <= 3.0f) hazardMark(w.haFrost, t, NAN, inH, hour,
true);
// Glaette: reine Wetter-Heuristik (0..3 C + Niederschlag), keine
// Strassenmessung
if (!isnan(t) && t <= 3.0f && t >= -2.0f && (p >= 40.0f || mm > 0.1f ||
rain > 0.1f))
hazardMark(w.haGlaette, t, NAN, inH, hour, true);
if (p >= 70.0f && (mm >= 3.0f || rain >= 3.0f)) hazardMark(w.haRegen, p,
mm, inH, hour, false);
if (c == 95 || c == 96 || c == 99) hazardMark(w.haGewitter, 0, NAN, inH,
hour, false);
if (wind >= 45.0f || gust >= 65.0f) hazardMark(w.haWind, wind, gust,
inH, hour, false);
if (snow > 0.0f || c == 71 || c == 73 || c == 75 || c == 77 || c == 85
|| c == 86)
hazardMark(w.haSchnee, 0, NAN, inH, hour, false);
if (!isnan(t) && t >= 30.0f) hazardMark(w.haHitze, t, NAN, inH, hour,
false);
}
w.gueltig = true;
if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
wetterShared = w;
wetterVersion = wetterVersion + 1;
xSemaphoreGive(dataMutex);
}
queuePublish("haus/innen/regen", "regen-wahrscheinlichkeit",
isnan(w.regenJetzt) ? 0.0f : w.regenJetzt);
return true;
}
void netTask(void* arg) {
unsigned long letzterWifi = millis();
unsigned long letzterLocal = 0, letzterAio = 0, letzteWetter = 0;
unsigned long localBackoff = RECONNECT_MIN, aioBackoff = RECONNECT_MIN;
unsigned long wetterWarte = 0;
bool ntpGestartet = false;
bool warVerbunden = false;
bool localWar = false, aioWar = false;
char pauseTopic[48];
snprintf(pauseTopic, sizeof(pauseTopic), "%s/feeds/pause", AIO_USER);
// Eindeutige Client-ID (aus der MAC): keine Kollision mit dem
// Aussen-ESP
char clientId[32];
snprintf(clientId, sizeof(clientId), "esp32-innen-%06lX", (unsigned
long)((ESP.getEfuseMac() >> 24) & 0xFFFFFF));
Serial.printf("MQTT Client-ID: %s\n", clientId);
// WLAN robust starten: Sleep aus (hilft bei manchen APs), keine
// erzwungene
// disconnect()-Schleife bei jedem Retry.
WiFi.persistent(false);
WiFi.onEvent(wifiEvent);
WiFi.mode(WIFI_STA);
WiFi.setSleep(false);
WiFi.setAutoReconnect(true);
WiFi.setHostname("esp32-fenster-innen");
Serial.printf("WLAN: starte Verbindung zu SSID '%s'\n", WIFI_SSID);
WiFi.begin(WIFI_SSID, WIFI_PASS);
configTzTime(TZ_INFO, "pool.ntp.org", "time.nist.gov");
unsigned long letzterWifiScan = 0;
for (;;) {
wdNet = true;
unsigned long jetzt = millis();
if (WiFi.status() != WL_CONNECTED) {
wifiVerbunden = false;
localMqttOk = false;
aioMqttOk = false;
// WLAN weg: alte MQTT-Sockets sofort verwerfen (sie sind sowieso tot)
// und
// nach der Rueckkehr ohne Wartezeit neu verbinden + neu abonnieren.
if (warVerbunden) {
warVerbunden = false;
localWifiClient.stop();
aioWifiClient.stop();
localBackoff = RECONNECT_MIN;
aioBackoff = RECONNECT_MIN;
letzterLocal = 0;
letzterAio = 0;
Serial.println("WLAN verloren: MQTT-Sockets geschlossen");
}
if (jetzt - letzterWifi >= 10000) {
letzterWifi = jetzt;
wl_status_t st = WiFi.status();
const char* name = "unbekannt";
switch (st) {
case WL_IDLE_STATUS: name = "IDLE"; break;
case WL_NO_SSID_AVAIL: name = "SSID NICHT GEFUNDEN"; break;
case WL_SCAN_COMPLETED: name = "SCAN ABGESCHLOSSEN"; break;
case WL_CONNECTED: name = "VERBUNDEN"; break;
case WL_CONNECT_FAILED: name = "VERBINDUNG FEHLGESCHLAGEN"; break;
case WL_CONNECTION_LOST: name = "VERBINDUNG VERLOREN"; break;
case WL_DISCONNECTED: name = "GETRENNT"; break;
default: break;
}
Serial.printf("WLAN: Status %d (%s), RSSI %d dBm\n", (int)st, name,
WiFi.RSSI());
Serial.println("WLAN: neuer Verbindungsversuch");
WiFi.begin(WIFI_SSID, WIFI_PASS);
// Alle 30 s pruefen, ob der konfigurierte 2,4-GHz-AP ueberhaupt
// sichtbar ist.
if (jetzt - letzterWifiScan >= 30000) {
letzterWifiScan = jetzt;
int n = WiFi.scanNetworks(false, true);
bool gefunden = false;
for (int i = 0; i < n; ++i) {
if (WiFi.SSID(i) == String(WIFI_SSID)) {
gefunden = true;
Serial.printf("WLAN: Ziel-SSID gefunden, Kanal %d, RSSI %d dBm\n",
WiFi.channel(i), WiFi.RSSI(i));
break;
}
}
if (!gefunden) Serial.printf("WLAN: SSID '%s' beim Scan NICHT gefunden.\n", WIFI_SSID);
WiFi.scanDelete();
}
}
vTaskDelay(pdMS_TO_TICKS(250));
continue;
}
warVerbunden = true;
wifiVerbunden = true;
wifiRssi = WiFi.RSSI();
if (!ntpGestartet) {
configTzTime(TZ_INFO, "pool.ntp.org", "time.nist.gov");
ntpGestartet = true;
Serial.println("NTP: Synchronisation gestartet");
}
static unsigned long letzterZeitStatus = 0;
if (jetzt - letzterZeitStatus >= 30000) {
letzterZeitStatus = jetzt;
time_t nt = time(nullptr);
unsigned long tm = aussenTempMs, fm = aussenFeuchteMs;
Serial.printf("Status: RSSI %d dBm, IP %s, Unix-Zeit %ld | MQTT lokal=%d aio=%d | Aussen: status=%d, Temp vor %ld s, Feuchte vor %ld s\n",
WiFi.RSSI(), WiFi.localIP().toString().c_str(), (long)nt,
(int)localClient.connected(), (int)aioClient.connected(),
(int)aussenStatus,
tm ? (long)(jetzt - tm) / 1000 : -1L, fm ? (long)(jetzt - fm) / 1000 :
-1L);
}
// --- lokaler Broker: nach JEDEM Connect alle Topics neu abonnieren ---
if (!localClient.connected()) {
localMqttOk = false;
if (jetzt - letzterLocal >= localBackoff) {
letzterLocal = jetzt;
if (localClient.connect(clientId)) {
Serial.println("Lokaler Broker verbunden");
localSubscribeMs = millis(); // ab hier: retained Nachrichten erwartet
bool ok1 = localClient.subscribe(T_AUSSEN_TEMP);
bool ok2 = localClient.subscribe(T_AUSSEN_FEUCHTE);
bool ok3 = localClient.subscribe(T_AUSSEN_STATUS);
bool ok4 = localClient.subscribe(T_ETF_DEPOTWERT);
bool ok5 = localClient.subscribe(T_ETF_EINSTANTD);
bool ok6 = localClient.subscribe(T_ETF_GEWINN);
bool ok7 = localClient.subscribe(T_ETF_PERFORMANCE);
bool ok8 = localClient.subscribe(T_ETF1_PERF);
bool ok9 = localClient.subscribe(T_ETF2_PERF);
bool ok10 = localClient.subscribe(T_ETF3_PERF);
bool ok11 = localClient.subscribe(T_ETF_30D);
bool ok12 = localClient.subscribe("haus/etf/depot_b/+");
bool ok13 = localClient.subscribe("haus/etf/gesamt/+");
bool ok14 = localClient.subscribe(T_LERN);
bool ok15 = localClient.subscribe(T_GESUND);
bool ok16 = localClient.subscribe(T_ANZ_DEPOT);
Serial.printf("MQTT subscribe Mac: lern=%d gesund=%d depot=%d\n", (int)ok14, (int)ok15, (int)ok16);
Serial.printf("MQTT subscribe Gesamtdepot: %d%d\n", (int)ok12, (int)ok13);
Serial.printf("MQTT subscribe: temp=%d feuchte=%d status=%d ETF=%d%d%d%d%d%d%d%d\n",
(int)ok1, (int)ok2, (int)ok3, (int)ok4, (int)ok5, (int)ok6, (int)ok7,
(int)ok8, (int)ok9, (int)ok10, (int)ok11);
localBackoff = RECONNECT_MIN;
} else {
Serial.printf("Lokaler Broker: Verbindung fehlgeschlagen (rc=%d)\n",
localClient.state());
localBackoff = min(localBackoff * 2, RECONNECT_MAX);
}
}
}
localMqttOk = localClient.connected();
if (localWar && !localMqttOk) Serial.printf("Lokaler Broker: Verbindung VERLOREN (state=%d)\n", localClient.state());
localWar = localMqttOk;
// --- Adafruit IO ---
if (!aioClient.connected()) {
aioMqttOk = false;
if (jetzt - letzterAio >= aioBackoff) {
letzterAio = jetzt;
if (aioClient.connect(clientId, AIO_USER, AIO_KEY)) {
Serial.println("Adafruit IO verbunden");
aioClient.subscribe(pauseTopic);
{ // letzten Schalterstand abrufen (Adafruit schickt ihn dann auf pauseTopic)
char getTopic[56];
snprintf(getTopic, sizeof(getTopic), "%s/get", pauseTopic);
aioClient.publish(getTopic, "");
}
{ // Aussenwerte auch ueber Adafruit (09.12.2026): mit Zeitstempel (/json) + letzter Wert sofort (/get)
static const char* const AFEEDS[2] = { "temp-aussen", "feuchte-aussen" };
char t[72];
for (int i = 0; i < 2; i++) {
snprintf(t, sizeof(t), "%s/feeds/%s/json", AIO_USER, AFEEDS[i]);
aioClient.subscribe(t);
snprintf(t, sizeof(t), "%s/feeds/%s", AIO_USER, AFEEDS[i]);
aioClient.subscribe(t);
snprintf(t, sizeof(t), "%s/feeds/%s/get", AIO_USER, AFEEDS[i]);
aioClient.publish(t, "");
}
}
aioBackoff = RECONNECT_MIN;
} else {
aioBackoff = min(aioBackoff * 2, RECONNECT_MAX);
}
}
}
aioMqttOk = aioClient.connected();
if (aioWar && !aioMqttOk) Serial.printf("Adafruit IO: Verbindung VERLOREN (state=%d)\n", aioClient.state());
aioWar = aioMqttOk;
// --- ausgehende Nachrichten ---
PubMsg m;
int guard = 0;
while (guard++ < 12 && xQueueReceive(pubQueue, &m, 0) == pdTRUE) {
if (m.local && localClient.connected())
localClient.publish(m.localTopic, m.payload);
if (m.aio && aioClient.connected()) {
char topic[64];
snprintf(topic, sizeof(topic), "%s/feeds/%s", AIO_USER, m.aioKey);
aioClient.publish(topic, m.payload);
}
}
if (pausePublishRequest && aioClient.connected()) {
char pl[4];
snprintf(pl, sizeof(pl), "%d", (int)pauseStatus);
aioClient.publish(pauseTopic, pl);
pausePublishRequest = false;
}
if (pauseLokalRequest && localClient.connected()) {
// fuer den Rollo-ESP: 1 = Pause ("stopp"), 0 = aktiv
localClient.publish("haus/innen/pause", pauseStatus == PAUSE_AKTIV_WERT ? "1" : "0", true);
pauseLokalRequest = false;
}
localClient.loop();
aioClient.loop();
// --- Wetter ---
if (jetzt - letzteWetter >= wetterWarte || letzteWetter == 0) {
letzteWetter = jetzt;
bool ok = holeWetter();
bool zeitDa = time(nullptr) > 1700000000;
wetterWarte = ok ? WETTER_INTERVALL : (zeitDa ? WETTER_RETRY : 3000UL);
// ohne NTP-Zeit bald erneut versuchen
if (letzteWetter == 0) letzteWetter = 1;
}
vTaskDelay(pdMS_TO_TICKS(20));
}
}
//
// ============================================================================
// Mikrofon-Task (Core 0)
//
// ============================================================================
void setupI2S() {
i2s_config_t i2s_config = {
.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
.sample_rate = 16000,
.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
.communication_format = I2S_COMM_FORMAT_STAND_I2S,
.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
.dma_buf_count = 4,
.dma_buf_len = 256,
.use_apll = false
};
i2s_pin_config_t pin_config = {
.bck_io_num = I2S_SCK,
.ws_io_num = I2S_WS,
.data_out_num = I2S_PIN_NO_CHANGE,
.data_in_num = I2S_SD
};
i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
i2s_set_pin(I2S_NUM_0, &pin_config);
}
void micTask(void* arg) {
static int32_t buffer[256];
for (;;) {
size_t bytesRead = 0;
esp_err_t e = i2s_read(I2S_NUM_0, buffer, sizeof(buffer), &bytesRead,
pdMS_TO_TICKS(200)); // mit Timeout!
int n = (int)(bytesRead / sizeof(int32_t));
if (e == ESP_OK && n > 0) {
double sumSquares = 0;
for (int i = 0; i < n; i++) {
int32_t s = buffer[i] >> 14;
sumSquares += (double)s * (double)s;
}
float rms = (float)sqrt(sumSquares / n);
float db = 20.0f * log10f(fmaxf(rms, 1.0f)); // dB (relativ, nicht kalibriert)
portENTER_CRITICAL(&micMux);
micSumme = micSumme + db;
micAnzahl = micAnzahl + 1;
portEXIT_CRITICAL(&micMux);
}
vTaskDelay(pdMS_TO_TICKS(60));
}
}
//
// ============================================================================
// Zeit, Aussenwerte, Verlauf, Raumklima
//
// ============================================================================
void aktualisiereZeit(unsigned long jetzt) {
time_t t = time(nullptr); // nie blockierend
if (t > 1700000000) {
zeitOk = true;
localtime_r(&t, &tmNow);
sekTick = (uint32_t)t;
} else {
zeitOk = false;
sekTick = (uint32_t)(jetzt / 1000);
}
}
// Wichtig: vorzeichenbehaftete Differenz. Der Zeitstempel wird im
// Net-Task gesetzt und kann
// minimal NEUER sein als gJetzt (Loop-Start) -> mit unsigned waere der
// Wert kurz "uralt".
bool aussenTempFrisch() {
unsigned long ms = aussenTempMs;
return aussenStatus != -1 && !isnan(aussenTemp) && ms != 0 &&
(long)(gJetzt - ms) < (long)AUSSEN_TIMEOUT;
}
bool aussenFeuchteFrisch() {
unsigned long ms = aussenFeuchteMs;
return aussenStatus != -1 && !isnan(aussenFeuchte) && ms != 0 &&
(long)(gJetzt - ms) < (long)AUSSEN_TIMEOUT;
}
// Aussentemperatur fuer die Anzeige: ausschliesslich vom anderen ESP
// per MQTT.
bool aussenTempAnzeige(float& t) {
if (aussenTempFrisch()) {
t = aussenTemp;
return true;
}
return false;
}
// Anzeigetext fuer Aussenwerte: der Wert - oder der Grund, warum keiner
// da ist:
// OFF = Aussen-ESP meldet sich per Last Will als offline
// MQTT = Innen-ESP ist nicht mit dem lokalen Broker verbunden
// alt = es gab schon Werte, aber sie sind aelter als AUSSEN_TIMEOUT
// -- = seit dem Start noch nie ein Wert empfangen
void aussenAnzeigeText(bool istTemp, char* out, size_t n) {
bool frisch = istTemp ? aussenTempFrisch() : aussenFeuchteFrisch();
if (frisch) {
snprintf(out, n, "%.0f", istTemp ? (float)aussenTemp :
(float)aussenFeuchte);
return;
}
unsigned long ms = istTemp ? aussenTempMs : aussenFeuchteMs;
if (aussenStatus == -1) strlcpy(out, "OFF", n);
else if (!localMqttOk) strlcpy(out, "MQTT", n);
else if (ms != 0) strlcpy(out, "alt", n);
else strlcpy(out, "--", n);
}
void verlaufHinzufuegen() {
// 5-min-Mittelwerte (falls noch keiner da ist: aktueller Wert)
float t = mVerlTemp.wert(), rh = mVerlRH.wert(), co2 = mVerlCO2.wert();
histTempI[verlaufKopf] = isnan(t) ? letzteTemp : t;
histRhI[verlaufKopf] = isnan(rh) ? letzteFeuchte : rh;
histCo2[verlaufKopf] = isnan(co2) ? letzterCO2 : co2;
mVerlTemp.reset();
mVerlRH.reset();
mVerlCO2.reset();
histTempA[verlaufKopf] = aussenTempFrisch() ? (float)aussenTemp : NAN;
histRhA[verlaufKopf] = aussenFeuchteFrisch() ? (float)aussenFeuchte :
NAN;
verlaufKopf = (verlaufKopf + 1) % VERLAUF_PUNKTE;
if (verlaufAnzahl < VERLAUF_PUNKTE) verlaufAnzahl++;
}
float teilScoreCO2(float co2) {
// CO2: ab 900 ppm beginnt die Lueftungsempfehlung.
// 1000 ppm entsprechen bewusst nur noch 40 Punkten.
if (co2 <= 600.0f) return 100.0f;
if (co2 <= 800.0f) return 100.0f - (co2 - 600.0f) * 20.0f / 200.0f;
if (co2 <= 900.0f) return 80.0f - (co2 - 800.0f) * 20.0f / 100.0f;
if (co2 <= 1000.0f) return 60.0f - (co2 - 900.0f) * 20.0f / 100.0f;
if (co2 <= 1200.0f) return 40.0f - (co2 - 1000.0f) * 15.0f / 200.0f;
if (co2 <= 1400.0f) return 25.0f - (co2 - 1200.0f) * 10.0f / 200.0f;
if (co2 <= 1600.0f) return 15.0f - (co2 - 1400.0f) * 10.0f / 200.0f;
if (co2 <= 1800.0f) return 5.0f - (co2 - 1600.0f) * 5.0f / 200.0f;
return 0.0f;
}
float teilScoreTemp(float t) {
// Temperatur: 20-23 C optimal; extreme Temperaturen werden deutlich
// bestraft.
if (t >= 20.0f && t <= 23.0f) return 100.0f;
if (t >= 18.0f && t < 20.0f) return 85.0f + (t - 18.0f) * 15.0f / 2.0f;
if (t >= 16.0f && t < 18.0f) return 65.0f + (t - 16.0f) * 20.0f / 2.0f;
if (t >= 15.0f && t < 16.0f) return 55.0f + (t - 15.0f) * 10.0f;
if (t < 15.0f) return fmaxf(0.0f, 55.0f - (15.0f - t) * 10.0f);
if (t > 23.0f && t <= 25.0f) return 100.0f - (t - 23.0f) * 15.0f / 2.0f;
if (t > 25.0f && t <= 27.0f) return 85.0f - (t - 25.0f) * 15.0f / 2.0f;
if (t > 27.0f && t <= 30.0f) return 70.0f - (t - 27.0f) * 10.0f / 3.0f;
if (t > 30.0f && t <= 32.0f) return 60.0f - (t - 30.0f) * 25.0f / 2.0f;
return fmaxf(0.0f, 35.0f - (t - 32.0f) * 35.0f / 3.0f);
}
float teilScoreFeuchte(float f) {
// Relative Feuchte: 40-60 % optimal.
if (f >= 40.0f && f <= 60.0f) return 100.0f;
if (f >= 30.0f && f < 40.0f) return 70.0f + (f - 30.0f) * 30.0f / 10.0f;
if (f > 60.0f && f <= 70.0f) return 100.0f - (f - 60.0f) * 30.0f /
10.0f;
if (f >= 20.0f && f < 30.0f) return 40.0f + (f - 20.0f) * 30.0f / 10.0f;
if (f > 70.0f && f <= 80.0f) return 70.0f - (f - 70.0f) * 30.0f / 10.0f;
if (f > 80.0f) return fmaxf(0.0f, 40.0f - (f - 80.0f) * 4.0f);
return fmaxf(0.0f, 40.0f - (20.0f - f) * 4.0f);
}
// Gewichteter geometrischer Score: schlechte Einzelwerte werden weniger
// stark
// von guten Werten kompensiert als bei einem normalen arithmetischen
// Mittel.
void aktualisiereScore() {
subCO2 = teilScoreCO2(letzterCO2);
subTemp = teilScoreTemp(letzteTemp);
subRH = teilScoreFeuchte(letzteFeuchte);
float roh = powf(fmaxf(subCO2, 0.0f), 0.50f)
* powf(fmaxf(subTemp, 0.0f), 0.25f)
* powf(fmaxf(subRH, 0.0f), 0.25f);
// CO2 ist fuer die Raumluft der wichtigste Einzelindikator.
// Daher bekommt der Gesamtscore bei erhoehtem CO2 zusaetzliche
// Obergrenzen.
if (letzterCO2 >= 1400.0f) roh = fminf(roh, 30.0f);
else if (letzterCO2 >= 1000.0f) roh = fminf(roh, 60.0f);
else if (letzterCO2 >= 900.0f) roh = fminf(roh, 75.0f);
if (isnan(scoreGlatt)) scoreGlatt = roh;
else scoreGlatt = (1.0f - RAUMKLIMA_GLAETTUNG) * scoreGlatt +
RAUMKLIMA_GLAETTUNG * roh;
}
int scoreInt() { return isnan(scoreGlatt) ? 0 :
constrain((int)roundf(scoreGlatt), 0, 100); }
//
// ============================================================================
// Warnungen: Berechnung mit Hysterese
//
// ============================================================================
uint8_t alertStufe(uint8_t id) { return id <= A_GLAETTE ? 3 : 2; }
bool hystHigh(bool on, float v, float onT, float offT) { return on ?
(v >= offT) : (v >= onT); }
bool hystLow(bool on, float v, float onT, float offT) { return on ? (v
<= offT) : (v <= onT); }
void zeitTextLang(char* out, size_t n, const Hazard& h) {
if (h.inH <= 0) strlcpy(out, "jetzt", n);
else snprintf(out, n, "ab %02d Uhr", (int)h.hour);
}
void zeitTextKurz(char* out, size_t n, const Hazard& h) {
if (h.inH <= 0) strlcpy(out, "jetzt", n);
else snprintf(out, n, "ab %02dh", (int)h.hour);
}
void alertBauen(uint8_t id, Alert& a) {
a.id = id;
a.stufe = alertStufe(id);
a.head[0] = a.kurz[0] = a.value[0] = a.hint[0] = 0;
char zl[16], zk[12];
switch (id) {
case A_CO2_HIGH:
strlcpy(a.head, "LUEFTEN", sizeof(a.head));
snprintf(a.kurz, sizeof(a.kurz), "%.0fppm", letzterCO2);
snprintf(a.value, sizeof(a.value), "%.0f ppm", letzterCO2);
strlcpy(a.hint, "Fenster oeffnen!", sizeof(a.hint));
break;
case A_CO2_MID:
strlcpy(a.head, "LUEFTEN", sizeof(a.head));
snprintf(a.kurz, sizeof(a.kurz), "%.0fppm", letzterCO2);
snprintf(a.value, sizeof(a.value), "%.0f ppm", letzterCO2);
strlcpy(a.hint, "CO2 erhoeht", sizeof(a.hint));
break;
case A_RH_MOLD:
strlcpy(a.head, "SCHIMMEL", sizeof(a.head));
snprintf(a.kurz, sizeof(a.kurz), "%.0f%%", letzteFeuchte);
snprintf(a.value, sizeof(a.value), "%.0f %% Feuchte", letzteFeuchte);
strlcpy(a.hint, "Stosslueften, heizen", sizeof(a.hint));
break;
case A_RH_HIGH:
strlcpy(a.head, "FEUCHTE", sizeof(a.head));
snprintf(a.kurz, sizeof(a.kurz), "%.0f%%", letzteFeuchte);
snprintf(a.value, sizeof(a.value), "%.0f %% Feuchte", letzteFeuchte);
strlcpy(a.hint, "Lueften empfohlen", sizeof(a.hint));
break;
case A_COLD:
strlcpy(a.head, "ZU KALT", sizeof(a.head));
snprintf(a.kurz, sizeof(a.kurz), "%.1fC", letzteTemp);
snprintf(a.value, sizeof(a.value), "%.1f C", letzteTemp);
strlcpy(a.hint, "Heizen empfohlen", sizeof(a.hint));
break;
case A_HOT_IN:
strlcpy(a.head, "ZU WARM", sizeof(a.head));
snprintf(a.kurz, sizeof(a.kurz), "%.1fC", letzteTemp);
snprintf(a.value, sizeof(a.value), "%.1f C", letzteTemp);
strlcpy(a.hint, "Abkuehlen, Rollo zu", sizeof(a.hint));
break;
case A_GEWITTER:
zeitTextLang(zl, sizeof(zl), wetter.haGewitter);
zeitTextKurz(zk, sizeof(zk), wetter.haGewitter);
strlcpy(a.head, "GEWITTER", sizeof(a.head));
strlcpy(a.kurz, zk, sizeof(a.kurz));
strlcpy(a.value, zl, sizeof(a.value));
strlcpy(a.hint, "Fenster schliessen", sizeof(a.hint));
break;
case A_GLAETTE:
zeitTextLang(zl, sizeof(zl), wetter.haGlaette);
zeitTextKurz(zk, sizeof(zk), wetter.haGlaette);
strlcpy(a.head, "GLAETTE", sizeof(a.head));
strlcpy(a.kurz, zk, sizeof(a.kurz));
snprintf(a.value, sizeof(a.value), "%.0f C, %s", wetter.haGlaette.val,
zl);
strlcpy(a.hint, "Vorsicht draussen", sizeof(a.hint));
break;
case A_FROST:
zeitTextLang(zl, sizeof(zl), wetter.haFrost);
zeitTextKurz(zk, sizeof(zk), wetter.haFrost);
strlcpy(a.head, "FROST", sizeof(a.head));
strlcpy(a.kurz, zk, sizeof(a.kurz));
snprintf(a.value, sizeof(a.value), "%.0f C, %s", wetter.haFrost.val,
zl);
strlcpy(a.hint, "Empfindliches schuetzen", sizeof(a.hint));
break;
case A_WIND:
strlcpy(a.head, "WIND", sizeof(a.head));
snprintf(a.kurz, sizeof(a.kurz), "%.0fkm/h", wetter.haWind.val);
snprintf(a.value, sizeof(a.value), "%.0f km/h", wetter.haWind.val);
snprintf(a.hint, sizeof(a.hint), "Boeen bis %.0f km/h",
isnan(wetter.haWind.val2) ? 0.0f : wetter.haWind.val2);
break;
case A_REGEN:
zeitTextLang(zl, sizeof(zl), wetter.haRegen);
zeitTextKurz(zk, sizeof(zk), wetter.haRegen);
strlcpy(a.head, "REGEN", sizeof(a.head));
strlcpy(a.kurz, zk, sizeof(a.kurz));
snprintf(a.value, sizeof(a.value), "%.0f %%, %s", wetter.haRegen.val,
zl);
strlcpy(a.hint, "Starkregen erwartet", sizeof(a.hint));
break;
case A_SCHNEE:
zeitTextLang(zl, sizeof(zl), wetter.haSchnee);
zeitTextKurz(zk, sizeof(zk), wetter.haSchnee);
strlcpy(a.head, "SCHNEE", sizeof(a.head));
strlcpy(a.kurz, zk, sizeof(a.kurz));
strlcpy(a.value, zl, sizeof(a.value));
strlcpy(a.hint, "Schnee in Vorhersage", sizeof(a.hint));
break;
case A_HITZE_OUT:
zeitTextLang(zl, sizeof(zl), wetter.haHitze);
zeitTextKurz(zk, sizeof(zk), wetter.haHitze);
strlcpy(a.head, "HITZE", sizeof(a.head));
strlcpy(a.kurz, zk, sizeof(a.kurz));
snprintf(a.value, sizeof(a.value), "%.0f C, %s", wetter.haHitze.val,
zl);
strlcpy(a.hint, "Viel trinken", sizeof(a.hint));
break;
default:
break;
}
}
void aktualisiereAlerts() {
bool neu[A_COUNT];
for (int i = 0; i < A_COUNT; i++) neu[i] = false;
if (innenGueltig) {
neu[A_CO2_HIGH] = hystHigh(alertAktiv[A_CO2_HIGH], letzterCO2, 1600,
1400);
neu[A_CO2_MID] = !neu[A_CO2_HIGH] && hystHigh(alertAktiv[A_CO2_MID],
letzterCO2, 900, 880);
neu[A_RH_MOLD] = hystHigh(alertAktiv[A_RH_MOLD], letzteFeuchte, 75, 72);
neu[A_RH_HIGH] = !neu[A_RH_MOLD] && hystHigh(alertAktiv[A_RH_HIGH],
letzteFeuchte, 60, 58);
neu[A_COLD] = hystLow(alertAktiv[A_COLD], letzteTemp, 20, 20.2f);
neu[A_HOT_IN] = hystHigh(alertAktiv[A_HOT_IN], letzteTemp, 27, 26.8f);
}
if (wetterFrisch) {
neu[A_GEWITTER] = wetter.haGewitter.on;
neu[A_GLAETTE] = wetter.haGlaette.on;
neu[A_FROST] = wetter.haFrost.on && !wetter.haGlaette.on;
neu[A_WIND] = wetter.haWind.on;
neu[A_REGEN] = wetter.haRegen.on;
neu[A_SCHNEE] = wetter.haSchnee.on;
neu[A_HITZE_OUT] = wetter.haHitze.on;
}
alertCount = 0;
for (int i = 0; i < A_COUNT; i++) {
if (neu[i] && !alertAktiv[i]) {
dirty = true;
}
if (!neu[i] && alertAktiv[i]) dirty = true;
alertAktiv[i] = neu[i];
if (neu[i]) alertBauen((uint8_t)i, alerts[alertCount++]);
}
}
//
// ============================================================================
// Zeichen-Helfer
//
// ============================================================================
int textBreite(const char* s) {
int16_t x1, y1;
uint16_t w, h;
display.getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
return (int)w;
}
void schriftKlein() {
display.setFont();
display.setTextSize(1);
}
void textMitte(const char* s, int cx, int y) {
display.setCursor(cx - textBreite(s) / 2, y);
display.print(s);
}
void textRechts(const char* s, int xr, int y) {
int16_t x1, y1;
uint16_t w, h;
display.getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
display.setCursor(xr - (x1 + (int)w), y); // x1: Versatz der GFX-Schriften, sonst ragt die letzte Ziffer raus
display.print(s);
}
// Text mittig mit der groessten passenden Schrift (12pt fett, 9pt fett,
// Standard)
void textFit(const char* s, int cx, int baseline, int maxW) {
const GFXfont* fonts[3] = { &FreeSansBold12pt7b, &FreeSansBold9pt7b,
nullptr };
for (int i = 0; i < 3; i++) {
display.setFont(fonts[i]);
display.setTextSize(1);
if (textBreite(s) <= maxW || i == 2) {
textMitte(s, cx, fonts[i] ? baseline : baseline - 7);
return;
}
}
}
// ---- Wetter-Icons (aus Grundformen, skalierbar) ----
enum IconTyp : uint8_t { IC_SONNE, IC_MOND, IC_TEILS, IC_WOLKE,
IC_NEBEL, IC_NIESEL, IC_REGEN, IC_SCHNEE, IC_GEWITTER, IC_UNBEKANNT };
IconTyp iconFuerCode(int code, bool nacht) {
if (code == 0 || code == 1) return nacht ? IC_MOND : IC_SONNE;
if (code == 2) return nacht ? IC_WOLKE : IC_TEILS;
if (code == 3) return IC_WOLKE;
if (code == 45 || code == 48) return IC_NEBEL;
if (code >= 51 && code <= 57) return IC_NIESEL;
if ((code >= 61 && code <= 67) || (code >= 80 && code <= 82)) return
IC_REGEN;
if ((code >= 71 && code <= 77) || code == 85 || code == 86) return
IC_SCHNEE;
if (code >= 95 && code <= 99) return IC_GEWITTER;
return IC_UNBEKANNT;
}
void wolke(int x, int y, int s, int g, uint16_t c) {
display.fillCircle(x + s * 3 / 10, y + s * 11 / 20, s / 5 + g, c);
display.fillCircle(x + s * 11 / 20, y + s * 9 / 20, s * 13 / 50 + g, c);
display.fillCircle(x + s * 3 / 4, y + s * 5 / 8, s / 6 + g, c);
display.fillRect(x + s * 3 / 10, y + s * 11 / 20 - g, s * 9 / 20, s /
4 + 2 * g, c);
}
void sonne(int cx, int cy, int r, int ri, int ro) {
display.fillCircle(cx, cy, r, FG);
for (int k = 0; k < 8; k++) {
float a = k * (float)PI / 4.0f;
display.drawLine(cx + (int)roundf(cosf(a) * ri), cy +
(int)roundf(sinf(a) * ri),
cx + (int)roundf(cosf(a) * ro), cy + (int)roundf(sinf(a) * ro), FG);
}
}
void zeichneIcon(IconTyp t, int x, int y, int s) {
switch (t) {
case IC_SONNE:
sonne(x + s / 2, y + s / 2, s / 5, s / 5 + 2, s / 5 + 5);
break;
case IC_MOND:
display.fillCircle(x + s / 2 - 1, y + s / 2, s * 3 / 10, FG);
display.fillCircle(x + s / 2 + s / 5 - 1, y + s / 2 - s / 8, s / 4, BG);
break;
case IC_TEILS:
sonne(x + s * 3 / 10, y + s * 3 / 10, s / 6, s / 6 + 2, s / 6 + 4);
wolke(x + s / 10, y + s / 5, s * 9 / 10, 2, BG);
wolke(x + s / 10, y + s / 5, s * 9 / 10, 0, FG);
break;
case IC_WOLKE:
wolke(x, y + s / 10, s, 0, FG);
break;
case IC_NEBEL:
for (int i = 0; i < 4; i++) {
int yy = y + s / 5 + i * (s / 5);
int xx = x + (i % 2 ? s / 5 : s / 12);
display.drawFastHLine(xx, yy, s * 3 / 4, FG);
display.drawFastHLine(xx, yy + 1, s * 3 / 4, FG);
}
break;
case IC_NIESEL:
case IC_REGEN: {
wolke(x, y - s / 12, s, 0, FG);
int n = (t == IC_REGEN) ? 3 : 2;
for (int i = 0; i < n; i++) {
int xx = x + s * (t == IC_REGEN ? 3 : 4) / 10 + i * (s / 5 + (t ==
IC_REGEN ? 0 : s / 10));
display.drawLine(xx + 2, y + s * 3 / 4, xx, y + s - 1, FG);
}
break;
}
case IC_SCHNEE:
wolke(x, y - s / 12, s, 0, FG);
display.fillCircle(x + s * 3 / 10, y + s * 4 / 5, 1, FG);
display.fillCircle(x + s / 2, y + s * 9 / 10, 1, FG);
display.fillCircle(x + s * 7 / 10, y + s * 4 / 5, 1, FG);
break;
case IC_GEWITTER: {
wolke(x, y - s / 12, s, 0, FG);
int bx = x + s * 11 / 20, by = y + s * 3 / 5;
display.drawLine(bx + 1, by, bx - s / 6, by + s / 5, FG);
display.drawLine(bx - s / 6, by + s / 5, bx + 1, by + s / 5, FG);
display.drawLine(bx + 1, by + s / 5, bx - s / 8, y + s - 1, FG);
display.drawLine(bx + 2, by, bx - s / 6 + 1, by + s / 5, FG);
break;
}
default:
wolke(x, y + s / 10, s, 0, FG);
display.setFont();
display.setTextSize(1);
display.setTextColor(BG);
display.setCursor(x + s / 2 - 2, y + s / 2 - 3);
display.print("?");
display.setTextColor(FG);
break;
}
}
// ---- Kopfzeile: Titel + Status-Icons oder Warn-Banner ----
int wifiBalken() {
if (!wifiVerbunden) return 0;
int r = wifiRssi;
return r > -55 ? 4 : (r > -65 ? 3 : (r > -75 ? 2 : 1));
}
// WLAN-Balken + MQTT-Symbol (rechts oben). MQTT verbunden = kleines
// Plus, getrennt = einzelner Punkt.
void zeichneStatusIcons(uint16_t c) {
int lvl = wifiBalken();
for (int i = 0; i < 4; i++) {
int h = 2 + i * 2;
int bx = OX + 110 + i * 4;
if (i < lvl) display.fillRect(bx, OY + 8 - h + 1, 3, h, c);
else display.drawFastHLine(bx, OY + 8, 3, c);
}
if (localMqttOk) display.fillCircle(OX + 107, OY + 6, 1, c);
else display.drawPixel(OX + 107, OY + 6, c);
}
void zeichneKopf(const char* titel) {
schriftKlein();
// Banner nur im normalen Modus (im Schlafmodus bleibt alles ruhig)
if (alertCount > 0 && !nachtmodus) {
const Alert& a = alerts[(gJetzt / BANNER_WECHSEL) % alertCount];
bool blink = ((gJetzt / 500UL) % 2UL) == 0;
if (blink) {
display.fillRect(0, OY, SCREEN_WIDTH, 10, FG);
display.setTextColor(BG);
char buf[40];
snprintf(buf, sizeof(buf), "! %s %s", a.head, a.kurz);
if (strlen(buf) > 17) buf[17] = 0;
display.setCursor(OX + 2, OY + 1);
display.print(buf);
zeichneStatusIcons(BG);
} else {
display.setTextColor(FG);
display.setCursor(OX + 2, OY + 1);
display.print(titel);
zeichneStatusIcons(FG);
display.drawFastHLine(0, OY + 9, SCREEN_WIDTH, FG);
}
display.setTextColor(FG);
return;
}
display.setTextColor(FG);
display.setCursor(OX + 2, OY + 1);
display.print(titel);
zeichneStatusIcons(FG);
display.drawFastHLine(0, OY + 9, SCREEN_WIDTH, FG);
}
//
// ============================================================================
// Seite HOME
//
// ============================================================================
void zeichneKlimaSymbol(int i, int cx, int y, uint16_t c) {
// Keine grossen Piktogramme: die kompakten Bezeichnungen
// CO2/T.I/T.A/LF.I/LF.A
// bleiben direkt ueber den Messwerten und sind auf dem 128x64-OLED
// klarer lesbar.
(void)i; (void)cx; (void)y; (void)c;
}
// Zahl mit einer Nachkommastelle und deutschem Komma
void kommaText(float v, char* out, size_t n) {
snprintf(out, n, "%.1f", v);
for (char* c = out; *c; c++) if (*c == '.') *c = ',';
}
// Grad-Zeichen (die GFX-Schriften haben keins): kleiner Kreis, oben links bei x/y
void gradZeichen(int x, int y, uint16_t c) {
display.drawCircle(x + 2, y + 2, 2, c);
}
// Seite HOME (09.12.2026): Uhrzeit schlanker, Werte mit Nachkommastelle,
// zwei Spalten INNEN | AUSSEN, CO2 oben rechts, Wetter-Symbol nur auf der Wetterseite
void zeichneHome() {
char titel[16];
if (zeitOk) snprintf(titel, sizeof(titel), "%s %02d.%02d.",
WOCHENTAG[tmNow.tm_wday], tmNow.tm_mday, tmNow.tm_mon + 1);
else strlcpy(titel, "Zeit ...", sizeof(titel));
zeichneKopf(titel);
bool blinkPhase = ((gJetzt / 500UL) % 2UL) == 0;
bool warnCO2 = !nachtmodus && innenGueltig && letzterCO2 >= 1000.0f;
bool warnTemp = !nachtmodus && innenGueltig && (letzteTemp < 20.0f || letzteTemp >= 27.0f);
bool warnRH = !nachtmodus && innenGueltig && letzteFeuchte >= 60.0f;
// --- Uhrzeit (normale Schrift) + Sekunden klein ---
char hhmm[8], ss[4];
if (zeitOk) {
snprintf(hhmm, sizeof(hhmm), "%02d:%02d", tmNow.tm_hour, tmNow.tm_min);
snprintf(ss, sizeof(ss), "%02d", tmNow.tm_sec);
} else {
strlcpy(hhmm, "--:--", sizeof(hhmm));
strlcpy(ss, "--", sizeof(ss));
}
display.setTextColor(FG);
display.setFont(&FreeSans9pt7b);
display.setCursor(OX + 2, OY + 24);
display.print(hhmm);
int w = textBreite(hhmm);
schriftKlein();
display.setCursor(OX + 2 + w + 3, OY + 17);
display.print(ss);
// --- CO2 oben rechts (invertiert blinkend ab 1000 ppm) ---
uint16_t cc = FG;
if (warnCO2 && blinkPhase) {
display.fillRect(OX + 66, OY + 11, 62, 15, FG);
cc = BG;
}
display.setTextColor(cc);
schriftKlein();
display.setCursor(OX + 68, OY + 17);
display.print("CO2");
char co2[8];
if (innenGueltig) snprintf(co2, sizeof(co2), "%.0f", letzterCO2);
else strlcpy(co2, "--", sizeof(co2));
display.setFont(&FreeSans9pt7b);
textRechts(co2, OX + 126, OY + 24);
display.setTextColor(FG);
// --- Raster ---
display.drawFastHLine(0, OY + 27, SCREEN_WIDTH, FG);
display.drawFastVLine(OX + 63, OY + 29, 35, FG);
schriftKlein();
display.setCursor(OX + 2, OY + 30);
display.print("INNEN");
display.setCursor(OX + 67, OY + 30);
display.print("AUSSEN");
// (Wetter-Symbol nur noch auf der Wetterseite: hier fehlt der Platz)
// --- Temperaturen gross mit einer Nachkommastelle ---
char ti[10], ta[10];
if (innenGueltig) kommaText(letzteTemp, ti, sizeof(ti));
else strlcpy(ti, "--", sizeof(ti));
bool aOk = aussenTempFrisch();
if (aOk) kommaText((float)aussenTemp, ta, sizeof(ta));
else aussenAnzeigeText(true, ta, sizeof(ta));
uint16_t ct = FG;
if (warnTemp && blinkPhase) {
display.fillRect(OX, OY + 38, 63, 14, FG);
ct = BG;
}
display.setTextColor(ct);
display.setFont(&FreeSansBold9pt7b);
display.setCursor(OX + 2, OY + 51);
display.print(ti);
if (innenGueltig) gradZeichen(OX + 3 + textBreite(ti), OY + 38, ct);
display.setTextColor(FG);
display.setCursor(OX + 67, OY + 51);
display.print(ta);
if (aOk) gradZeichen(OX + 68 + textBreite(ta), OY + 38, FG);
// --- Luftfeuchte klein mit einer Nachkommastelle ---
char fi[12], fa[12], buf[16];
if (innenGueltig) { kommaText(letzteFeuchte, buf, sizeof(buf)); snprintf(fi, sizeof(fi), "%s%%", buf); }
else strlcpy(fi, "--", sizeof(fi));
if (aussenFeuchteFrisch()) { kommaText((float)aussenFeuchte, buf, sizeof(buf)); snprintf(fa, sizeof(fa), "%s%%", buf); }
else aussenAnzeigeText(false, fa, sizeof(fa));
schriftKlein();
uint16_t cf = FG;
if (warnRH && blinkPhase) {
display.fillRect(OX, OY + 54, 63, 10, FG);
cf = BG;
}
display.setTextColor(cf);
display.setCursor(OX + 2, OY + 56);
display.print("LF ");
display.print(fi);
display.setTextColor(FG);
display.setCursor(OX + 67, OY + 56);
display.print("LF ");
display.print(fa);
}
//
// ============================================================================
// Seite WETTER (3 Tage)
//
// ============================================================================
void zeichneWetterSeite() {
zeichneKopf("WETTER");
if (!wetterFrisch) {
schriftKlein();
textMitte("keine Wetterdaten", 64, 34);
return;
}
for (int i = 0; i < WETTER_TAGE; i++) {
const TagWetter& t = wetter.tag[i];
int x0 = i * 43;
int cx = x0 + 21;
char label[8];
if (i == 0) strlcpy(label, "HEUTE", sizeof(label));
else if (i == 1) strlcpy(label, "MORGEN", sizeof(label));
else if (strlen(t.datum) >= 10)
strlcpy(label, WOCHENTAG[wochentagAusDatum(atoi(t.datum), atoi(t.datum +
5), atoi(t.datum + 8))], sizeof(label));
else strlcpy(label, "--", sizeof(label));
schriftKlein();
if (i == 0) {
display.fillRoundRect(OX + cx - 17, OY + 11, 35, 11, 3, FG);
display.setTextColor(BG);
} else {
display.setTextColor(FG);
}
textMitte(label, OX + cx, OY + 13);
display.setTextColor(FG);
zeichneIcon(iconFuerCode(t.code, false), OX + cx - 11, OY + 24, 22);
char tb[12];
snprintf(tb, sizeof(tb), "%.0f/%.0f", t.tmax, t.tmin);
textMitte(tb, OX + cx, OY + 47);
// Regen: Tropfen + Prozent
char rb[8];
snprintf(rb, sizeof(rb), "%.0f%%", isnan(t.regen) ? 0.0f : t.regen);
int rw = textBreite(rb);
int rx = OX + cx - (rw + 8) / 2;
display.fillTriangle(rx + 2, OY + 55, rx, OY + 59, rx + 4, OY + 59, FG);
display.fillCircle(rx + 2, OY + 59, 2, FG);
display.setCursor(rx + 8, OY + 56);
display.print(rb);
if (i < WETTER_TAGE - 1)
for (int y = 12; y < 63; y += 3) display.drawPixel(OX + x0 + 42, OY + y,
FG);
}
}
//
// ============================================================================
// Seite VERLAUF (3 Sparklines)
//
// ============================================================================
void zeichneSparkZeile(int y, const char* label, const char* wert, const
float* innen, const float* aussen,
float raster, float minSpanne) {
schriftKlein();
display.setTextColor(FG);
display.setCursor(OX + 2, y);
display.print(label);
display.setCursor(OX + 2, y + 8);
display.print(wert);
const int GX = OX + 46, GW = 80, GH = 15;
int n = verlaufAnzahl;
if (n < 2) return;
int start = (verlaufKopf - n + VERLAUF_PUNKTE) % VERLAUF_PUNKTE;
float mn = 1e9f, mx = -1e9f;
for (int i = 0; i < n; i++) {
int idx = (start + i) % VERLAUF_PUNKTE;
float vi = innen[idx];
if (!isnan(vi)) { mn = fminf(mn, vi); mx = fmaxf(mx, vi); }
if (aussen) {
float va = aussen[idx];
if (!isnan(va)) { mn = fminf(mn, va); mx = fmaxf(mx, va); }
}
}
if (mn > mx) return;
mn = floorf(mn / raster) * raster;
mx = ceilf(mx / raster) * raster;
if (mx - mn < minSpanne) {
float mid = (mx + mn) / 2.0f;
mn = mid - minSpanne / 2.0f;
mx = mid + minSpanne / 2.0f;
}
auto yPos = [&](float v) { return y + (int)((GH - 1) * (mx - v) / (mx -
mn) + 0.5f); };
int lastX = -1, lastY = -1;
for (int i = 0; i < n; i++) {
int idx = (start + i) % VERLAUF_PUNKTE;
int x = GX + GW - 1 - ((n - 1 - i) * (GW - 1)) / (VERLAUF_PUNKTE - 1);
if (aussen && !isnan(aussen[idx]) && (i % 2 == 0)) display.drawPixel(x,
yPos(aussen[idx]), FG);
float vi = innen[idx];
if (isnan(vi)) { lastX = -1; continue; }
int py = yPos(vi);
if (lastX >= 0) display.drawLine(lastX, lastY, x, py, FG);
else display.drawPixel(x, py, FG);
lastX = x;
lastY = py;
}
if (lastX >= 0) display.drawPixel(lastX, lastY, FG);
}
void zeichneTrendSeite() {
char titel[20];
snprintf(titel, sizeof(titel), "VERLAUF %luh", VERLAUF_STUNDEN);
zeichneKopf(titel);
char v1[10], v2[10], v3[10];
snprintf(v1, sizeof(v1), "%.0f", letzterCO2);
snprintf(v2, sizeof(v2), "%.1fC", letzteTemp);
snprintf(v3, sizeof(v3), "%.0f%%", letzteFeuchte);
zeichneSparkZeile(OY + 12, "CO2 ppm", v1, histCo2, nullptr, 100.0f,
400.0f);
zeichneSparkZeile(OY + 29, "TEMP", v2, histTempI, histTempA, 1.0f,
2.0f);
zeichneSparkZeile(OY + 46, "FEUCHTE", v3, histRhI, histRhA, 5.0f,
10.0f);
}
//
// ============================================================================
// Seite DEPOT
//
// ============================================================================
const char* etfSignPct(float v, char* out, size_t n) {
 if (isnan(v)) { strlcpy(out, "--", n); return out; }
 snprintf(out, n, "%+.1f%%", v);
 return out;
}

void etfEuro(float v, char* out, size_t n) {
 if (isnan(v)) { strlcpy(out, "--", n); return; }
 long cents = lroundf(fabsf(v) * 100.0f);
 long euros = cents / 100;
 int cent = (int)(cents % 100);
 char tmp[16];
 snprintf(tmp, sizeof(tmp), "%ld.%02d", euros, cent);
 if (v < 0) snprintf(out, n, "-%s", tmp);
 else snprintf(out, n, "+%s", tmp);
}

void zeichneDepotSeite() {
 zeichneKopf("DEPOT");
 if (!etfGueltig) {
 schriftKlein();
 textMitte("keine Depotdaten", 64, OY + 25);
 textMitte("Python / MQTT ...", 64, OY + 38);
 return;
 }

 // Kopfzeile: Depotwert | Gewinn/Verlust | Gesamtperformance.
 // Bewusst kompakt, damit alle drei Werte in einer Zeile bleiben.
 char value[20], pnlEur[20], perf[16], top[64];
 etfEuro(etfDepotwert, value, sizeof(value));
 if (value[0] == '+') memmove(value, value + 1, strlen(value));
 etfEuro(etfGewinn, pnlEur, sizeof(pnlEur));
 snprintf(perf, sizeof(perf), "%+.1f%%", etfPerformance);

 // Eine Nachkommastelle beim Depotwert spart Breite; Gewinn und Performance
 // bleiben genauer, damit die Anzeige sinnvoll lesbar bleibt.
 char valueShort[20];
 float vRounded = roundf(etfDepotwert * 10.0f) / 10.0f;
 long cents = lroundf(fabsf(vRounded) * 100.0f);
 long euros = cents / 100;
 int cent10 = (int)((cents % 100) / 10);
 snprintf(valueShort, sizeof(valueShort), "%ld.%d", euros, cent10);

 // Kopfzeile: feste Positionen statt Leerzeichen, damit auch +100.00
 // bzw. +10.3% nicht umbrechen. Prozentanzeige bewusst mit einer
 // Nachkommastelle.
 schriftKlein();
 display.setTextColor(FG);
 display.setCursor(OX + 2, OY + 18);
 display.print(valueShort);
 display.setCursor(OX + 45, OY + 18);
 display.print(pnlEur);
 textRechts(perf, OX + 126, OY + 18);

 // Linke Spalte: Tagesveraenderung der drei ETFs.
 char w[12], e[12], eu[12];
 etfSignPct(etf1Perf, w, sizeof(w));
 etfSignPct(etf2Perf, e, sizeof(e));
 etfSignPct(etf3Perf, eu, sizeof(eu));

 // Graph rechts: ca. 2/3 der Displaybreite.
 // Er beginnt erst unter der Kopfzeile, damit nichts mehr ueberlappt.
 const int GX = OX + 52;
 const int GY = OY + 28;
 const int GW = 74;
 const int GH = 34;

 display.setTextColor(FG);
 display.setCursor(OX + 1, OY + 34); display.print("1 "); display.print(w);
 display.setCursor(OX + 1, OY + 44); display.print("2 "); display.print(e);
 display.setCursor(OX + 1, OY + 54); display.print("3 "); display.print(eu);

 // Rechter Bereich: 30-Tage-Depotperformance.
 if (etfPerf30N <= 0) {
 display.drawRect(GX, GY, GW, GH, FG);
 return;
 }

 float mn = etfPerf30[0], mx = etfPerf30[0];
 for (int i = 1; i < etfPerf30N; i++) {
 mn = fminf(mn, etfPerf30[i]);
 mx = fmaxf(mx, etfPerf30[i]);
 }

 float span = mx - mn;
 if (span < 1.0f) {
 float mid = (mx + mn) * 0.5f;
 mn = mid - 0.5f;
 mx = mid + 0.5f;
 } else {
 float pad = span * 0.15f;
 mn -= pad;
 mx += pad;
 }

 display.drawRect(GX, GY, GW, GH, FG);

 // Null-Linie, falls 0% im sichtbaren Bereich liegt.
 if (mn < 0.0f && mx > 0.0f) {
 int zy = GY + 1 + (int)roundf((GH - 3) * (mx / (mx - mn)));
 if (zy > GY && zy < GY + GH - 1)
 display.drawFastHLine(GX + 1, zy, GW - 2, FG);
 }

 if (etfPerf30N == 1) {
 // Noch kein Verlauf vorhanden: nur der aktuelle Tagespunkt.
 // Er sitzt links am Anfang der Zeitachse und wird als einzelnes Pixel gezeichnet.
 int y = GY + 1 + (int)roundf((GH - 3) * (mx - etfPerf30[0]) / (mx - mn));
 y = constrain(y, GY + 2, GY + GH - 3);
 display.drawPixel(GX + 5, y, FG);
 return;
 }

 int lastX = -1, lastY = -1;
 for (int i = 0; i < etfPerf30N; i++) {
 int x = GX + 2 + (i * (GW - 5)) / (etfPerf30N - 1);
 int y = GY + 1 + (int)roundf((GH - 3) * (mx - etfPerf30[i]) / (mx - mn));
 y = constrain(y, GY + 1, GY + GH - 2);
 if (lastX >= 0) display.drawPixel(x, y, FG);
 else display.drawPixel(x, y, FG);
 // Verbindung ebenfalls nur 1 Pixel dick.
 if (lastX >= 0) {
 int dx = x - lastX;
 int dy = y - lastY;
 int steps = max(abs(dx), abs(dy));
 for (int s = 1; s <= steps; s++) {
 int px = lastX + (dx * s) / steps;
 int py = lastY + (dy * s) / steps;
 display.drawPixel(px, py, FG);
 }
 }
 lastX = x;
 lastY = y;
 }
 display.drawPixel(lastX, lastY, FG);
}

//
// ============================================================================
// Seite GESAMTDEPOT (Depot A + Depot B)
//
// ============================================================================
// Prozent kompakt: eine Nachkommastelle, ab 10 % ohne
void depotPct(float v, char* out, size_t n) {
if (isnan(v)) { strlcpy(out, "--", n); return; }
if (fabsf(v) >= 9.95f) snprintf(out, n, "%+.0f%%", v);
else snprintf(out, n, "%+.1f%%", v);
}
// Euro ohne Nachkommastellen
void depotEuroGanz(float v, char* out, size_t n) {
if (isnan(v)) { strlcpy(out, "--", n); return; }
snprintf(out, n, "%.0f", v);
}
// 30-Tage-Performance (in %) als Linie im Rahmen, mit Null-Linie
void zeichne30Tage(const float* werte, int n, int GX, int GY, int GW, int GH) {
display.drawRect(GX, GY, GW, GH, FG);
if (n <= 0) return;
float mn = werte[0], mx = werte[0];
for (int i = 1; i < n; i++) {
mn = fminf(mn, werte[i]);
mx = fmaxf(mx, werte[i]);
}
float span = mx - mn;
if (span < 1.0f) {
float mid = (mx + mn) * 0.5f;
mn = mid - 0.5f;
mx = mid + 0.5f;
} else {
mn -= span * 0.15f;
mx += span * 0.15f;
}
auto yPos = [&](float v) {
int y = GY + 1 + (int)roundf((GH - 3) * (mx - v) / (mx - mn));
return constrain(y, GY + 1, GY + GH - 2);
};
if (mn < 0.0f && mx > 0.0f) {
int zy = yPos(0.0f);
for (int x = GX + 2; x < GX + GW - 2; x += 3) display.drawPixel(x, zy, FG);
}
if (n == 1) {
display.fillCircle(GX + GW - 4, yPos(werte[0]), 1, FG);
return;
}
int lastX = -1, lastY = -1;
for (int i = 0; i < n; i++) {
int x = GX + 2 + (i * (GW - 5)) / (n - 1);
int y = yPos(werte[i]);
if (lastX >= 0) display.drawLine(lastX, lastY, x, y, FG);
else display.drawPixel(x, y, FG);
lastX = x;
lastY = y;
}
display.fillCircle(lastX, lastY, 1, FG); // heutiger Stand
}
// Ganzzahliger Euro-Betrag mit Vorzeichen, z. B. "+1220" / "-35"
void depotEuroVz(float v, char* out, size_t n) {
if (isnan(v)) { strlcpy(out, "--", n); return; }
snprintf(out, n, "%+.0f", v);
}
// Kompakter Euro-Betrag mit Vorzeichen fuer Skala/Zeilen: "+850", "+4,2k", "-1,5k"
void depotKurz(float v, char* out, size_t n) {
if (isnan(v)) { strlcpy(out, "--", n); return; }
float a = fabsf(v);
if (a < 999.5f) { snprintf(out, n, "%+.0f", v); return; }
float k = v / 1000.0f;
if (fabsf(k - roundf(k)) < 0.05f) snprintf(out, n, "%+.0fk", k);
else snprintf(out, n, "%+.1fk", k);
for (char* p = out; *p; p++) if (*p == '.') *p = ',';
}
// 21789 -> "21.789"
void depotEuroPunkt(float v, char* out, size_t n) {
if (isnan(v)) { strlcpy(out, "--", n); return; }
long x = lroundf(v);
char roh[16];
snprintf(roh, sizeof(roh), "%ld", labs(x));
int len = strlen(roh), j = 0;
if (x < 0 && j < (int)n - 1) out[j++] = '-';
for (int i = 0; i < len && j < (int)n - 1; i++) {
if (i > 0 && (len - i) % 3 == 0 && j < (int)n - 1) out[j++] = '.';
out[j++] = roh[i];
}
out[j] = 0;
}
// Glatte Schrittweite (10, 20, 50, 100, 200, 500, 1000, ...), hoechstens 4 Schritte
float depotSchritt(float spanne) {
const float f[3] = {1.0f, 2.0f, 5.0f};
for (float b = 10.0f; b < 1e7f; b *= 10.0f)
for (int k = 0; k < 3; k++) if (spanne <= 4.0f * f[k] * b) return f[k] * b;
return 1e7f;
}
// Verlauf "Plus seit Beginn" (EUR) mit Skala. Ein Wert pro Kalendertag, letzter = heute.
void zeichnePlusVerlauf(const float* werte, int n, int GX, int GY, int GW, int GH) {
display.drawRect(GX, GY, GW, GH, FG);
if (n <= 0) return;
float mn = werte[0], mx = werte[0];
for (int i = 1; i < n; i++) { mn = fminf(mn, werte[i]); mx = fmaxf(mx, werte[i]); }
float st = depotSchritt(fmaxf(mx - mn, 1.0f));
float lo = floorf(mn / st) * st, hi = ceilf(mx / st) * st;
if (hi - lo < st * 0.5f) hi = lo + st;
auto yPos = [&](float v) {
int y = GY + 1 + (int)roundf((GH - 3) * (hi - v) / (hi - lo));
return constrain(y, GY + 1, GY + GH - 2);
};
auto xPos = [&](int i) { return n > 1 ? GX + 2 + (i * (GW - 5)) / (n - 1) : GX + GW - 4; };
// gepunktete Hilfslinien an jedem Skalenschritt
for (float v = lo + st; v < hi - st * 0.01f; v += st) {
int y = yPos(v);
for (int x = GX + 2; x < GX + GW - 2; x += 3) display.drawPixel(x, y, FG);
}
// Nulllinie gestrichelt, falls das Plus einmal ins Minus geht
if (lo < 0.0f && hi > 0.0f) {
int zy = yPos(0.0f);
for (int x = GX + 2; x < GX + GW - 2; x += 5) display.drawFastHLine(x, zy, 3, FG);
}
// Striche an Monatsanfaengen (aus der aktuellen Uhrzeit zurueckgerechnet)
time_t heute = time(nullptr);
if (heute > 1700000000 && n > 1) {
for (int i = 1; i < n; i++) {
time_t t = heute - (time_t)(n - 1 - i) * 86400;
struct tm tt;
localtime_r(&t, &tt);
if (tt.tm_mday == 1) display.drawFastVLine(xPos(i), GY + GH - 4, 3, FG);
}
}
// Kurve
if (n == 1) display.fillCircle(xPos(0), yPos(werte[0]), 1, FG);
int lastX = -1, lastY = -1;
for (int i = 0; i < n; i++) {
int x = xPos(i), y = yPos(werte[i]);
if (lastX >= 0) display.drawLine(lastX, lastY, x, y, FG);
lastX = x; lastY = y;
}
display.fillCircle(lastX, lastY, 1, FG); // heutiger Stand
// Skala: oberer und unterer Wert links, schwarz hinterlegt
schriftKlein();
char sHi[12], sLo[12];
depotKurz(hi, sHi, sizeof(sHi));
depotKurz(lo, sLo, sizeof(sLo));
display.fillRect(GX + 1, GY + 1, textBreite(sHi) + 2, 9, BG);
display.fillRect(GX + 1, GY + GH - 10, textBreite(sLo) + 2, 9, BG);
display.setTextColor(FG);
display.setCursor(GX + 2, GY + 2);
display.print(sHi);
display.setCursor(GX + 2, GY + GH - 9);
display.print(sLo);
}
// GESAMTDEPOT (Wunsch 07.12.2026):
// oben links gross der Gesamtwert aller Investments (Sparplan A + Fonds + Depot B + Depot C),
// rechts drei Zeilen Plus seit Beginn: A (Sparplan), F (Fonds), B (Depot B),
// darunter ueber die volle Breite der Verlauf "Plus seit Beginn" (3 Monate) mit Skala.
void zeichneGesamtSeite() {
if (!gesGueltig) { // noch keine Depot B-/Gesamtwerte: alte Depot-A-Seite
zeichneDepotSeite();
return;
}
zeichneKopf("GESAMTDEPOT");
char wert[16];
depotEuroPunkt(gesDepotwert, wert, sizeof(wert));
// rechts oben: Plus seit Beginn je Baustein
const char* lbl[3] = {"A  ", "F  ", "B  "};
float val[3] = {aSeitBeginn, fSeitBeginn, bSeitBeginn};
char zeile[3][20];
int breiteMax = 0;
schriftKlein();
display.setTextColor(FG);
for (int i = 0; i < 3; i++) {
char z[14];
depotEuroVz(val[i], z, sizeof(z));
snprintf(zeile[i], sizeof(zeile[i]), "%s%s", lbl[i], z);
textRechts(zeile[i], OX + 126, OY + 11 + i * 8);
breiteMax = max(breiteMax, textBreite(zeile[i]));
}
int rechtsFrei = OX + 126 - breiteMax - 4;
// links oben gross: Gesamtwert
display.setFont(&FreeSansBold12pt7b);
int w = textBreite(wert);
display.setCursor(OX + 1, OY + 29);
display.print(wert);
schriftKlein();
if (OX + 1 + w + 3 + 18 <= rechtsFrei) {
display.setCursor(OX + 1 + w + 3, OY + 22);
display.print("EUR");
}
// unten: Verlauf Plus seit Beginn (3 Monate) mit Skala, volle Breite
zeichnePlusVerlauf(gesVerlauf, gesVerlaufN, OX + 1, OY + 34, 125, 29);
}
//
// ============================================================================
// Seite RAUMKLIMA
//
// ============================================================================
void zeichneBalkenZeile(int y, const char* label, float score) {
schriftKlein();
display.setTextColor(FG);
display.setCursor(OX + 2, y);
display.print(label);
const int BXL = OX + 28, BWD = 76;
display.drawRect(BXL, y, BWD, 7, FG);
int fill = (int)((BWD - 4) * constrain(score, 0.0f, 100.0f) / 100.0f);
if (fill > 0) display.fillRect(BXL + 2, y + 2, fill, 3, FG);
char sb[6];
snprintf(sb, sizeof(sb), "%d", (int)roundf(score));
textRechts(sb, OX + 126, y);
}
// Kopien der Mac-Daten fuer die UI (kurz gesperrt)
LernDaten lernKopie() {
LernDaten d;
taskENTER_CRITICAL(&macMux);
d = lernShared;
taskEXIT_CRITICAL(&macMux);
return d;
}
GesundDaten gesundKopie() {
GesundDaten g;
taskENTER_CRITICAL(&macMux);
g = gesundShared;
taskEXIT_CRITICAL(&macMux);
return g;
}
// Lerntimer laeuft (oder ist pausiert) und die Nachricht ist nicht uralt
bool lernAktiv() {
LernDaten d = lernKopie();
if (!d.gueltig || !d.aktiv || !zeitOk) return false;
long alter = (long)time(nullptr) - d.ts;
return alter > -120 && alter < 12L * 3600L;
}
const char* scoreWort(int s) {
return s >= 90 ? "Top" : (s >= 75 ? "Gut" : (s >= 50 ? "Mittel" : "Schlecht"));
}
// Eine Haelfte der Bewertungsseite: Titel, grosse Zahl, Wort
void zeichneScoreHaelfte(int x0, const char* titel, int score, const char* wort) {
const int cx = OX + x0 + 31;
schriftKlein();
display.setTextColor(FG);
textMitte(titel, cx, OY + 13);
char sb[6];
if (score >= 0) snprintf(sb, sizeof(sb), "%d", score);
else strlcpy(sb, "--", sizeof(sb));
display.setFont(&FreeSansBold18pt7b);
textMitte(sb, cx, OY + 46);
schriftKlein();
textMitte(wort, cx, OY + 52);
}
// Seite BEWERTUNG (09.12.2026): links Zimmer-Score, rechts Gesundheits-Score vom Mac
void zeichneLuftSeite() {
zeichneKopf("BEWERTUNG");
int zimmer = innenGueltig ? scoreInt() : -1;
const char* zkat;
if (!innenGueltig) zkat = "k. Daten";
else if (letzterCO2 >= 1400.0f) zkat = "Schlecht";
else if (letzterCO2 >= 900.0f) zkat = "Lueften!";
else zkat = scoreWort(zimmer);
// Limitierender Faktor fuers Zimmer (statt "Gut", wenn etwas hakt)
if (innenGueltig && letzterCO2 < 900.0f && zimmer < 75) {
float worst = 85.0f;
if (subTemp < worst) { worst = subTemp; zkat = (letzteTemp < 21.5f) ? "zu kalt" : "zu warm"; }
if (subRH < worst) { worst = subRH; zkat = (letzteFeuchte < 50.0f) ? "zu trocken" : "zu feucht"; }
}
GesundDaten g = gesundKopie();
long alter = zeitOk ? (long)time(nullptr) - g.ts : 0;
bool gOk = g.gueltig && alter < 36L * 3600L;
char gwort[16];
if (!gOk) strlcpy(gwort, "Mac aus?", sizeof(gwort));
else if (g.schlafMin > 0) snprintf(gwort, sizeof(gwort), "Schl. %d:%02d", g.schlafMin / 60, g.schlafMin % 60);
else strlcpy(gwort, scoreWort(g.score), sizeof(gwort));
zeichneScoreHaelfte(0, "ZIMMER", zimmer, zkat);
display.drawFastVLine(OX + 64, OY + 13, 46, FG);
zeichneScoreHaelfte(65, "GESUNDHEIT", gOk ? g.score : -1, gwort);
}
// Seite LERNEN (09.12.2026): erscheint automatisch, solange der Lerntimer am Mac laeuft
void lernDauerText(long sek, char* out, size_t n) {
long a = labs(sek);
if (a >= 3600) snprintf(out, n, "%s%ld:%02ld:%02ld", sek < 0 ? "+" : "", a / 3600, (a % 3600) / 60, a % 60);
else snprintf(out, n, "%s%02ld:%02ld", sek < 0 ? "+" : "", a / 60, a % 60);
}
void stundenText(int minuten, char* out, size_t n) {
snprintf(out, n, "%d:%02d", minuten / 60, minuten % 60);
}
void zeichneLernSeite() {
LernDaten d = lernKopie();
long jetztS = zeitOk ? (long)time(nullptr) : d.ts;
long seit = d.laeuft ? max(0L, jetztS - d.ts) : 0L;
long rest = d.rest - seit;                   // laufender Countdown
int heute = d.heute + (int)(seit / 60);
int woche = d.woche + (int)(seit / 60);
bool blink = ((gJetzt / 500UL) % 2UL) == 0;
bool fertig = rest <= 0;
// --- Kopfzeile: Fach als Marke links, Status Mitte, Uhrzeit rechts ---
schriftKlein();
char fach[12];
strlcpy(fach, d.fach[0] ? d.fach : "LERNEN", sizeof(fach));
int fw = textBreite(fach) + 6;
display.fillRoundRect(OX, OY, fw, 10, 2, FG);
display.setTextColor(BG);
display.setCursor(OX + 3, OY + 1);
display.print(fach);
display.setTextColor(FG);
const char* status = !d.laeuft ? "PAUSE" : (fertig ? "ZIEL!" : "FOKUS");
if (d.laeuft && !fertig) status = "";
if (status[0] && (d.laeuft || blink)) textMitte(status, OX + 66, OY + 1);
char uhr[8];
if (zeitOk) snprintf(uhr, sizeof(uhr), "%02d:%02d", tmNow.tm_hour, tmNow.tm_min);
else strlcpy(uhr, "--:--", sizeof(uhr));
textRechts(uhr, OX + 127, OY + 1);
// --- grosse Restzeit (bzw. Ueberzeit mit +) ---
char t[12];
lernDauerText(rest, t, sizeof(t));
display.setFont(strlen(t) > 6 ? &FreeSansBold12pt7b : &FreeSansBold18pt7b);
if (!d.laeuft && !blink) {
// pausiert: Zeit blinkt
} else {
textMitte(t, OX + 64, OY + 38);
}
// --- Fortschritt der Einheit ---
const int PX = OX + 2, PW = 124, PY = OY + 43;
display.drawRoundRect(PX, PY, PW, 6, 2, FG);
long ziel = (long)d.ziel * 60L;
if (ziel > 0) {
long gemacht = ziel - rest;
int fill = (int)constrain((long)(PW - 4) * gemacht / ziel, 0L, (long)(PW - 4));
if (fill > 0) display.fillRect(PX + 2, PY + 2, fill, 2, FG);
}
// --- Fusszeile: heute / Woche, bei Bedarf Hinweis ---
schriftKlein();
char zeile[32];
bool co2Warn = innenGueltig && letzterCO2 >= 1000.0f;
if (fertig && d.laeuft) {
if (blink) {
display.fillRect(OX, OY + 53, 128, 11, FG);
display.setTextColor(BG);
}
textMitte("Ziel erreicht: Pause!", OX + 64, OY + 55);
display.setTextColor(FG);
} else if (co2Warn && ((gJetzt / 4000UL) % 2UL) == 0) {
snprintf(zeile, sizeof(zeile), "CO2 %.0f - lueften", letzterCO2);
display.fillRect(OX, OY + 53, 128, 11, FG);
display.setTextColor(BG);
textMitte(zeile, OX + 64, OY + 55);
display.setTextColor(FG);
} else {
char h[10];
stundenText(heute, h, sizeof(h));
snprintf(zeile, sizeof(zeile), "Heute %s", h);
display.setCursor(OX + 1, OY + 55);
display.print(zeile);
// Woche in Stunden mit Komma; invertiert, wenn mehr als 30 min hinter dem Soll bis jetzt
int wz = (woche + 3) / 6; // Zehntelstunden
bool hinten = d.wSoll > 0 && woche < d.wSoll - 30;
snprintf(zeile, sizeof(zeile), "Wo %d,%d/%d", wz / 10, wz % 10, (d.wZiel + 30) / 60);
if (hinten) { // hinter dem Soll: Wochenwert invertiert
int zw = textBreite(zeile);
display.fillRect(OX + 127 - zw - 2, OY + 53, zw + 3, 11, FG);
display.setTextColor(BG);
}
textRechts(zeile, OX + 127, OY + 55);
display.setTextColor(FG);
}
}
//
// ============================================================================
// Nachtuhr (optional), Vollbild-Warnung
//
// ============================================================================
void zeichneNachtUhr() {
char hhmm[8], ss[4], datum[24];
if (zeitOk) {
snprintf(hhmm, sizeof(hhmm), "%02d:%02d", tmNow.tm_hour, tmNow.tm_min);
snprintf(ss, sizeof(ss), "%02d", tmNow.tm_sec);
snprintf(datum, sizeof(datum), "%s %02d.%02d.%04d",
WOCHENTAG[tmNow.tm_wday], tmNow.tm_mday, tmNow.tm_mon + 1,
tmNow.tm_year + 1900);
} else {
strlcpy(hhmm, "--:--", sizeof(hhmm));
strlcpy(ss, "--", sizeof(ss));
strlcpy(datum, "", sizeof(datum));
}
display.setTextColor(FG);
display.setFont(&FreeSansBold18pt7b);
int w1 = textBreite(hhmm);
display.setFont(&FreeSans9pt7b);
int w2 = textBreite(ss);
int x0 = (SCREEN_WIDTH - (w1 + 3 + w2)) / 2 + OX;
display.setFont(&FreeSansBold18pt7b);
display.setCursor(x0, OY + 36);
display.print(hhmm);
display.setFont(&FreeSans9pt7b);
display.setCursor(x0 + w1 + 3, OY + 36);
display.print(ss);
schriftKlein();
textMitte(datum, OX + 64, OY + 48);
}
void zeichneModal() {
Alert a;
alertBauen((uint8_t)modalId, a);
bool blinkPhase = (gJetzt - modalStart) < 3000;
bool invert = blinkPhase ? (((gJetzt - modalStart) / 500) % 2 == 0) :
false;
uint16_t c = invert ? BG : FG;
if (invert) display.fillRect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, FG);
display.setTextColor(c);
schriftKlein();
textMitte("ACHTUNG", 64, 2);
// Warndreiecke links/rechts
const int tx[2] = { 14, 114 };
for (int i = 0; i < 2; i++) {
display.drawTriangle(tx[i], 1, tx[i] - 6, 11, tx[i] + 6, 11, c);
display.drawFastVLine(tx[i], 4, 4, c);
display.drawPixel(tx[i], 9, c);
}
display.setTextColor(c);
textFit(a.head, 64, 31, 124);
textFit(a.value, 64, 47, 124);
display.setTextColor(c);
schriftKlein();
textMitte(a.hint, 64, 54);
display.setTextColor(FG);
}
//
// ============================================================================
// Display-Steuerung: Ein/Aus, Kontrast (Dimmen), Rendering,
// Seitenwechsel
//
// ============================================================================
void setzeKontrast(uint8_t v) {
display.ssd1306_command(SSD1306_SETCONTRAST);
display.ssd1306_command(v);
}
void oledEin(bool ein) {
if (ein == oledAn) return;
oledAn = ein;
display.ssd1306_command(ein ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
Serial.println(ein ? "OLED: EIN" : "OLED: AUS");
if (ein) {
dirty = true;
letzterTick = 0xFFFFFFFF;
}
}
// Kontrast sanft zum Ziel (hell/gedimmt) fahren
void aktualisiereKontrast() {
uint8_t ziel = nachtmodus ? OLED_KONTRAST_NACHT : OLED_KONTRAST_HELL;
if (!oledAn || kontrastIst == ziel) return;
if (gJetzt - letzterKontrastSchritt < KONTRAST_SCHRITT_MS) return;
letzterKontrastSchritt = gJetzt;
int d = (int)ziel - (int)kontrastIst;
int schritt = d > 0 ? min(d, KONTRAST_SCHRITT) : -min(-d,
KONTRAST_SCHRITT);
kontrastIst = (uint8_t)((int)kontrastIst + schritt);
setzeKontrast(kontrastIst);
}
void zeichneSeite() {
switch (aktSeite) {
case S_HOME: zeichneHome(); break;
case S_WETTER: zeichneWetterSeite(); break;
case S_TREND: zeichneTrendSeite(); break;
case S_LUFT: zeichneLuftSeite(); break;
case S_DEPOT: zeichneGesamtSeite(); break;
case S_LERN: zeichneLernSeite(); break;
}
}
void renderFrame() {
display.clearDisplay();
if (nachtmodus && !NACHT_ROTATION) {
// Schlafmodus: statische Anzeige, keine Rotation, keine
// Vollbild-Warnungen
if (NACHT_NUR_UHR) zeichneNachtUhr();
else zeichneHome();
} else {
zeichneSeite();
}
display.display();
dirty = false;
letzterTick = sekTick;
letzterRender = gJetzt;
letzterBannerSlot = gJetzt / BANNER_WECHSEL;
}
void wechsleSeite(Seite neu) {
if (neu == aktSeite) {
seiteSeit = gJetzt;
return;
}
const size_t N = sizeof(altBuf);
// aktuell sichtbaren Frame sichern (bei laufender Animation: deren
// Ziel)
memcpy(altBuf, uebergangAktiv ? neuBuf : display.getBuffer(), N);
aktSeite = neu;
seiteSeit = gJetzt;
display.clearDisplay();
zeichneSeite();
memcpy(neuBuf, display.getBuffer(), N);
uebergangAktiv = true;
uebergangSchritt = 0;
uebergangLetzt = 0;
}
void uebergangWeiter() {
if (gJetzt - uebergangLetzt < 20) return;
uebergangLetzt = gJetzt;
int s = UEBERGANG_X[uebergangSchritt];
uint8_t* b = display.getBuffer();
for (int p = 0; p < SCREEN_HEIGHT / 8; p++) {
uint8_t* o = b + p * SCREEN_WIDTH;
const uint8_t* a = altBuf + p * SCREEN_WIDTH;
const uint8_t* n = neuBuf + p * SCREEN_WIDTH;
memcpy(o, a + s, SCREEN_WIDTH - s);
memcpy(o + SCREEN_WIDTH - s, n, s);
}
display.display();
uebergangSchritt++;
if (uebergangSchritt >= UEBERGANG_N) {
uebergangAktiv = false;
letzterRender = gJetzt;
letzterTick = sekTick;
dirty = false;
}
}
bool seiteRelevant(Seite s) {
switch (s) {
case S_HOME: return true;
case S_WETTER: return wetterFrisch;
case S_TREND: return verlaufAnzahl >= 3;
case S_LUFT: return innenGueltig;
case S_DEPOT: return gesGueltig || etfGueltig;
case S_LERN: return lernAktiv();
}
return false;
}
unsigned long depotBis = 0;
void rotationTick() {
// 1) Depot auf Abruf ("Finanzen" am Mac) hat Vorrang
if (depotBis) {
if (gJetzt < depotBis) {
if (aktSeite != S_DEPOT) wechsleSeite(S_DEPOT);
return;
}
depotBis = 0;
rotIdx = 0;
wechsleSeite(lernAktiv() ? S_LERN : S_HOME);
return;
}
// 2) Tastendruck: kurz manuell blaettern
if (manuellBis) {
if (gJetzt < manuellBis) return;
manuellBis = 0;
rotIdx = 0;
wechsleSeite(lernAktiv() ? S_LERN : S_HOME);
return;
}
// 3) Lerntimer laeuft: Lernseite bleibt stehen
if (lernAktiv()) {
if (aktSeite != S_LERN) wechsleSeite(S_LERN);
return;
}
if (aktSeite == S_LERN) { // Timer gerade beendet -> normale Uebersicht
rotIdx = 0;
wechsleSeite(S_HOME);
return;
}
unsigned long dwell = DWELL_NEBEN;
if (aktSeite == S_HOME) dwell = DWELL_HOME;
else if (aktSeite == S_WETTER) dwell = DWELL_WETTER;
else if (aktSeite == S_DEPOT) dwell = DWELL_DEPOT;
if (gJetzt - seiteSeit < dwell) return;
for (int i = 0; i < ROTATION_N; i++) {
rotIdx = (rotIdx + 1) % ROTATION_N;
Seite s = ROTATION[rotIdx];
if (seiteRelevant(s)) {
wechsleSeite(s);
return;
}
}
seiteSeit = gJetzt;
}
// Zimmerlicht-Erkennung (eigene Lux-Schwellen + Entprellung):
// schnell hell, wenn Licht angeht; erst nach einigen Sekunden dunkel,
// wenn es ausgeht.
void aktualisiereZimmerlicht() {
if (!luxGueltig) return;
bool roh = lichtRohAn;
if (!roh && letzteLux > DISPLAY_LICHT_AN_LUX) roh = true;
else if (roh && letzteLux < DISPLAY_LICHT_AUS_LUX) roh = false;
if (roh != lichtRohAn) {
lichtRohAn = roh;
lichtRohSeit = gJetzt;
}
unsigned long entprell = lichtRohAn ? LICHT_AN_ENTPRELL :
LICHT_AUS_ENTPRELL;
if (lichtRohAn != zimmerLichtAn && (gJetzt - lichtRohSeit) >= entprell)
{
zimmerLichtAn = lichtRohAn;
Serial.printf("[licht] Zimmerlicht %s (%.1f lux)\n", zimmerLichtAn ?
"AN" : "AUS", letzteLux);
dirty = true;
}
}
void aktualisiereAnzeige() {
// Pixel-Shift alle 2 Minuten (Einbrennschutz)
int shift = (int)((gJetzt / 120000UL) % 4);
OX = shift & 1;
OY = (shift >> 1) & 1;
// --- Schlafmodus: 21:00-08:00 + Zimmer dunkel. Das OLED ist dann aus
// und
// wird ausschliesslich durch PIR-Bewegung (2 min) bzw. Taster kurz
// geweckt.
bool schlafZeit = zeitOk && (tmNow.tm_hour >= SCHLAF_START_STUNDE ||
tmNow.tm_hour < SCHLAF_ENDE_STUNDE);
bool nacht = schlafZeit && !zimmerLichtAn;
if (nacht != nachtmodus) {
nachtmodus = nacht;
Serial.printf("Anzeige: %s\n", nacht ? "SCHLAFMODUS (gedimmt)" :
"normal (hell)");
modalId = -1;
uebergangAktiv = false;
aktSeite = S_HOME;
rotIdx = 0;
manuellBis = 0;
seiteSeit = gJetzt;
dirty = true;
}
// --- OLED: nachts normalerweise AUS; PIR/Taster schalten es fuer 2 min
// auf Kontrast 1 ---
bool pause = pauseStatus == PAUSE_AKTIV_WERT;
bool nachtWake = nachtmodus && gJetzt < nachtBewegungBis;
oledEin(!pause && !(nachtmodus && NACHT_DISPLAY_AUS && !nachtWake));
if (!oledAn) return; // nichts zeichnen, solange das OLED aus ist
aktualisiereKontrast();
if (uebergangAktiv) {
uebergangWeiter();
return;
}
if (depotAnfrageSek > 0) {
int sek = depotAnfrageSek;
depotAnfrageSek = 0;
if (gesGueltig || etfGueltig) {
depotBis = gJetzt + (unsigned long)sek * 1000UL;
if (depotBis == 0) depotBis = 1;
manuellBis = 0;
modalId = -1;
if (nachtmodus) nachtBewegungBis = gJetzt + (unsigned long)sek * 1000UL;
}
}
if ((!nachtmodus || NACHT_ROTATION) && modalId < 0) {
rotationTick();
if (uebergangAktiv) return;
}
bool neu = dirty || (sekTick != letzterTick);
if (modalId >= 0 && (gJetzt - letzterRender) >= 250) neu = true;
if (!nachtmodus && modalId < 0 && alertCount > 0 && (gJetzt / 500UL) !=
letzterWarnBlinkSlot) neu = true;
bool homeWarn = !nachtmodus && modalId < 0 && aktSeite == S_HOME &&
innenGueltig &&
(letzterCO2 >= 800.0f || letzteFeuchte >= 60.0f ||
letzteTemp < 20.0f || letzteTemp >= 27.0f);
if (homeWarn && (gJetzt / 500UL) != letzterWarnBlinkSlot) {
letzterWarnBlinkSlot = gJetzt / 500UL;
neu = true;
}
if (neu) renderFrame();
}
//
// ============================================================================
// Taster
//
// ============================================================================
void kurzerTastendruck() {
if (pauseStatus == PAUSE_AKTIV_WERT) return; // OLED ist aus
if (modalId >= 0) { // Vollbild-Warnung quittieren
modalId = -1;
dirty = true;
return;
}
if (nachtmodus) { // im Schlafmodus: Display 2 min auf niedrigster Stufe
bool schonWach = !NACHT_DISPLAY_AUS || gJetzt < nachtBewegungBis;
nachtBewegungBis = gJetzt + NACHT_PEEK;
dirty = true;
// erster Druck weckt nur; ist das Display schon an, blaettert er weiter
if (!schonWach || !NACHT_ROTATION) return;
}
static const Seite MAN[] = { S_LERN, S_HOME, S_WETTER, S_TREND, S_LUFT };
constexpr int MAN_N = sizeof(MAN) / sizeof(MAN[0]);
depotBis = 0;
int idx = 0;
for (int i = 0; i < MAN_N; i++)
if (MAN[i] == aktSeite) idx = i;
for (int i = 0; i < MAN_N; i++) { // naechste sinnvolle Seite (Lernseite nur bei laufendem Timer)
idx = (idx + 1) % MAN_N;
if (MAN[idx] != S_LERN || lernAktiv()) break;
}
manuellBis = gJetzt + MANUELL_DAUER;
wechsleSeite(MAN[idx]);
}
void langerTastendruck() {
// Pause umschalten; das OLED folgt in aktualisiereAnzeige() (aus bei
// Pause)
pauseStatus = pauseStatus ? 0 : 1;
pausePublishRequest = true;
pauseLokalRequest = true;
dirty = true;
Serial.printf("Pause-Status per Taster: %d\n", (int)pauseStatus);
}
void verarbeiteTaster() {
bool down = digitalRead(BUTTON_PIN) == LOW;
if (down != tasterRoh) {
tasterRoh = down;
tasterRohMs = gJetzt;
}
if ((gJetzt - tasterRohMs) >= 30 && down != tasterStabil) {
tasterStabil = down;
if (down) {
tasterDownMs = gJetzt;
langGefeuert = false;
} else if (!langGefeuert) {
kurzerTastendruck();
}
}
if (tasterStabil && !langGefeuert && (gJetzt - tasterDownMs) >=
LANGER_DRUCK_MS) {
langGefeuert = true;
langerTastendruck();
}
}
//
// ============================================================================
// Sensoren, Licht/PIR, Wetter-Sync
//
// ============================================================================
void verarbeiteLichtUndBewegung() {
if (digitalRead(PIR_PIN) == HIGH) {
letzteBewegung = gJetzt;
jemalsBewegungErkannt = true;
// Nachts weckt Bewegung das OLED fuer 2 min auf der niedrigsten Stufe.
bool schlafZeit = zeitOk && (tmNow.tm_hour >= SCHLAF_START_STUNDE ||
tmNow.tm_hour < SCHLAF_ENDE_STUNDE);
if (schlafZeit && !zimmerLichtAn && istDunkel) {
nachtBewegungBis = gJetzt + NACHT_BEWEGUNG_DAUER;
dirty = true;
}
}
int ziel = 0;
if (istDunkel && jemalsBewegungErkannt && (gJetzt - letzteBewegung <
NACHLEUCHT_DAUER)) ziel = ZIEL_HELLIGKEIT;
if (gJetzt - letzterFadeSchritt >= FADE_SCHRITT_MS) {
letzterFadeSchritt = gJetzt;
if (aktuelleHelligkeit < ziel) aktuelleHelligkeit++;
else if (aktuelleHelligkeit > ziel) aktuelleHelligkeit--;
ledcWrite(LED_CHANNEL, aktuelleHelligkeit);
}
if (gJetzt - letzteLichtMessung >= LICHT_INTERVALL) {
letzteLichtMessung = gJetzt;
float lux = lightMeter.readLightLevel();
if (lux >= 0) {
letzteLux = lux;
luxGueltig = true;
mPubLux.add(lux);
if (istDunkel && lux > HELL_SCHWELLE) istDunkel = false;
else if (!istDunkel && lux < DUNKEL_SCHWELLE) istDunkel = true;
if (istDunkel && !warVorherDunkel) jemalsBewegungErkannt = false;
warVorherDunkel = istDunkel;
}
}
}
void liesSensoren() {
if (gJetzt - letzteSensorAbfrage >= SENSOR_INTERVALL) {
letzteSensorAbfrage = gJetzt;
bool ready = false;
scd4x.getDataReadyStatus(ready);
if (ready) {
uint16_t co2 = 0;
float t = 0, h = 0;
if (scd4x.readMeasurement(co2, t, h) == 0 && co2 != 0) { // co2 == 0:
// ungueltige Messung
letzterCO2 = co2;
letzteTemp = t;
letzteFeuchte = h;
mPubCO2.add(co2);
mPubTemp.add(t);
mPubRH.add(h);
mVerlCO2.add(co2);
mVerlTemp.add(t);
mVerlRH.add(h);
innenGueltig = true;
letzteInnenMs = gJetzt;
aktualisiereScore();
dirty = true;
}
}
}
if (innenGueltig && (gJetzt - letzteInnenMs) > INNEN_TIMEOUT)
innenGueltig = false;
if (innenGueltig && (verlaufAnzahl == 0 || (gJetzt -
letzterVerlaufMs) >= VERLAUF_INTERVALL)) {
letzterVerlaufMs = gJetzt;
verlaufHinzufuegen();
}
// Jede Minute: Mittelwerte des letzten Fensters senden (lokal + Adafruit IO).
// Leere Mittelwerte (NAN) werden von queuePublish() uebersprungen.
if (gJetzt - letzterPublish >= PUBLISH_INTERVALL) {
letzterPublish = gJetzt;
float mCo2 = gCo2.add(mPubCO2.wert());
if (!isnan(mCo2)) mCo2 = roundf(mCo2);
float mTemp = gTemp.add(mPubTemp.wert());
float mRh = gFeuchte.add(mPubRH.wert());
float mLux = gLicht.add(mPubLux.wert());
queuePublish("haus/innen/co2", "co2", mCo2);
queuePublish("haus/innen/temp", "temp-innen", mTemp);
queuePublish("haus/innen/feuchte", "feuchte-innen", mRh);
mPubCO2.reset();
mPubTemp.reset();
mPubRH.reset();
mPubLux.reset();
float summe;
int anzahl;
portENTER_CRITICAL(&micMux);
summe = micSumme;
anzahl = micAnzahl;
micSumme = 0;
micAnzahl = 0;
portEXIT_CRITICAL(&micMux);
float lautstaerke = gLaut.add(anzahl > 0 ? summe / anzahl : NAN);
queuePublish("haus/innen/lautstaerke", "lautstaerke-aussen", lautstaerke);
queuePublish("haus/innen/licht", "licht-innen", mLux);
Serial.printf("Geglaettet: CO2 %.0f ppm | %.2f C | %.1f %% | %.1f dB | %.1f lx\n",
mCo2, mTemp, mRh, lautstaerke, mLux);
}
}
void syncWetter() {
if (wetterVersion != wetterVersionUI) {
if (xSemaphoreTake(dataMutex, 0) == pdTRUE) {
wetter = wetterShared;
wetterVersionUI = wetterVersion;
xSemaphoreGive(dataMutex);
wetterStandMs = gJetzt;
dirty = true;
}
}
bool frisch = wetter.gueltig && (gJetzt - wetterStandMs) <
WETTER_MAX_ALTER;
if (frisch != wetterFrisch) {
wetterFrisch = frisch;
dirty = true;
}
}
//
// ============================================================================
// setup / loop
//
// ============================================================================
void zeigeSplash(const char* zeile2) {
display.clearDisplay();
display.setTextColor(FG);
display.setFont(&FreeSansBold12pt7b);
textMitte("FENSTER", 64, 26);
display.setFont(&FreeSans9pt7b);
textMitte("Innen", 64, 46);
schriftKlein();
textMitte(zeile2, 64, 55);
display.display();
}
void setup() {
Serial.begin(115200);
delay(300);
setenv("TZ", TZ_INFO, 1);
tzset();
dataMutex = xSemaphoreCreateMutex();
pubQueue = xQueueCreate(24, sizeof(PubMsg));
esp_timer_create_args_t wa = {};
wa.callback = &watchdogCheck;
wa.name = "watchdog";
esp_timer_create(&wa, &watchdogTimer);
esp_timer_start_periodic(watchdogTimer, 30000000);
Wire.begin(21, 22);
Wire.setClock(100000);
Wire.setTimeOut(50);
if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
Serial.println("OLED nicht gefunden, pruefe Verkabelung!");
}
display.cp437(true);
display.setTextWrap(false); // nichts in die naechste Zeile umbrechen (Werte am rechten Rand)
kontrastIst = OLED_KONTRAST_HELL;
setzeKontrast(kontrastIst);
display.clearDisplay();
zeigeSplash("starte ...");
scd4x.begin(Wire, SCD41_I2C_ADDR_62);
scd4x.stopPeriodicMeasurement();
delay(500);
scd4x.startPeriodicMeasurement();
lightMeter.begin();
setupI2S();
pinMode(PIR_PIN, INPUT);
pinMode(BUTTON_PIN, INPUT_PULLUP);
ledcSetup(LED_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
ledcAttachPin(LED_PIN, LED_CHANNEL);
for (int i = 0; i < A_COUNT; i++) {
alertAktiv[i] = false;
alertTakeoverMs[i] = 0;
}
localClient.setServer(LOCAL_BROKER_IP, LOCAL_BROKER_PORT);
localClient.setCallback(localCallback);
localClient.setBufferSize(1536); // fuer den 3-Monats-Verlauf des Gesamtdepots
localClient.setSocketTimeout(4);
localClient.setKeepAlive(MQTT_KEEPALIVE_LOCAL);
aioClient.setServer(AIO_SERVER, AIO_PORT);
aioClient.setCallback(aioCallback);
aioClient.setBufferSize(1024); // JSON-Nachrichten mit Zeitstempel sind ~400 Byte
aioClient.setSocketTimeout(4);
aioClient.setKeepAlive(MQTT_KEEPALIVE_AIO);
xTaskCreatePinnedToCore(netTask, "net", 12288, NULL, 1, NULL, 0);
xTaskCreatePinnedToCore(micTask, "mic", 3072, NULL, 1, NULL, 0);
delay(700);
seiteSeit = millis();
Serial.println("Setup fertig.");
}
void loop() {
gJetzt = millis();
wdUi = true;
aktualisiereZeit(gJetzt);
verarbeiteTaster();
verarbeiteLichtUndBewegung();
aktualisiereZimmerlicht();
liesSensoren();
syncWetter();
if (gJetzt - letzteAlertPruefung >= 2000) {
letzteAlertPruefung = gJetzt;
aktualisiereAlerts();
}
aktualisiereAnzeige();
#if DEBUG_LOOP_LAG
unsigned long dauer = millis() - gJetzt;
if (dauer > 120) Serial.printf("[lag] loop %lu ms\n", dauer);
#endif
delay(2);
}