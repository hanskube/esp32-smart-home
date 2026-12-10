// Schreibtisch-Touch: ein Touch-Feld steuert den Lerntimer im Übersicht-Widget.
//
//   tippen        -> kein Timer: starten (Fach vom Lern-Coach) · läuft: Pause · Pause: weiter
//   doppelt       -> Fach wechseln (Mac sagt das Fach an)
//   dreifach      -> Lernzeit eine Stufe hoch (30, 45 min, 1 h, 1:20 … bis 6 h; Mac sagt sie an)
//   vierfach      -> Lernzeit eine Stufe runter
//   lang drücken  -> beenden und speichern (ab 1,2 s, LED blinkt zur Bestätigung)
//
// Weg der Daten: ESP --MQTT haus/schreibtisch/touch--> touch_bridge.py (Mac)
//                --> Befehlsdatei (TOUCH_COMMAND_FILE) --> Desktop-Lerntimer
// Rückmeldung:   Widget --MQTT haus/lern/timer--> ESP --> blaue LED
//                (an = Timer läuft · langsam blinken = Pause · aus = kein Timer)
//
// Anschluss: Touch-Fläche (Alu/Kupferband, ca. 4x4 cm) über EIN durchgehendes Kabel an GPIO 4.
//            Sonst nichts. ESP per USB versorgen.
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include "secrets.h"   // WIFI_SSID, WIFI_PASS, LOCAL_BROKER_IP (gleiche Datei wie beim Innen-ESP)

// ---------------- Einstellungen
constexpr int   TOUCH_PIN      = 4;      // T0
constexpr int   LED_PIN        = 2;      // blaue Board-LED
// Schwelle passt sich an: Am Mac-USB fällt der Wert beim Berühren um ~60 %, am Steckdosen-Netzteil
// (ESP „schwebt“, keine Erdung) oft nur um 10–20 %. Deshalb: berührt, wenn der Wert um mehr als
// max(MIN_ABFALL × Ruhewert, RAUSCH_FAKTOR × Rauschen) fällt – höchstens aber MAX_ABFALL.
constexpr float MIN_ABFALL     = 0.08f;  // mindestens 8 % unter Ruhe
constexpr float MAX_ABFALL     = 0.20f;  // nie mehr als 20 % verlangen (alter Wert)
constexpr float RAUSCH_FAKTOR  = 6.0f;   // Abstand zum gemessenen Rauschen
constexpr unsigned long TIPP_MAX_MS  = 600;   // kürzer = Tippen
constexpr unsigned long LANG_MS      = 1200;  // länger = lang drücken
constexpr unsigned long SPERRE_MS    = 80;    // Entprellen nach dem Loslassen
constexpr unsigned long DOPPEL_MS    = 350;   // so lange auf einen weiteren Tipp warten
constexpr bool ROHWERTE_ZEIGEN = true;        // Rohwerte im seriellen Monitor (zum Einstellen)
constexpr uint16_t BROKER_PORT = 1883;

static const char* T_TOUCH  = "haus/schreibtisch/touch";
static const char* T_STATUS = "haus/schreibtisch/status";
static const char* T_LERN   = "haus/lern/timer";   // retained vom Widget: a,l,FACH,... oder "0"

WiFiClient netz;
PubSubClient mqtt(netz);

// ---------------- Touch-Zustand
float ruhe = 0;                 // gelernter Ruhewert
float rauschen = 1.0f;          // typische Schwankung ohne Berührung
float abfall() { float a = RAUSCH_FAKTOR * rauschen; if (a < MIN_ABFALL * ruhe) a = MIN_ABFALL * ruhe; if (a > MAX_ABFALL * ruhe) a = MAX_ABFALL * ruhe; return a; }
bool  beruehrt = false;
unsigned long druckStart = 0, sperreBis = 0;
unsigned long obenSeit = 0;      // seit wann der Wert (während Berührung) wieder über der Loslass-Schwelle ist
int untenZaehler = 0;            // wie viele Messungen in Folge unter der Schwelle
constexpr unsigned long LOS_ENTPRELL_MS = 90;  // erst als losgelassen werten, wenn so lange oben
bool  langGemeldet = false;
int   tippZahl = 0;             // Tipps in der Serie (1 = tipp, 2 = doppel, 3 = dreifach, 4+ = vierfach)
unsigned long tippWartetBis = 0;

// ---------------- LED-Zustand
enum TimerZustand { KEIN, LAEUFT, PAUSE };
volatile TimerZustand timer = KEIN;
unsigned long blitzBis = 0;     // kurzes Quittungs-Blinken
int blitzArt = 0;               // 1 = Tippen (schnell), 2 = Lang (langsam), 3 = Fehler

float touchMessen() {
  // Median aus 5 Messungen: einzelne Ausreißer (am Steckdosen-Netzteil häufig) fallen raus
  uint16_t v[5];
  for (int i = 0; i < 5; i++) v[i] = touchRead(TOUCH_PIN);
  for (int i = 1; i < 5; i++) { uint16_t x = v[i]; int j = i - 1; while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; } v[j + 1] = x; }
  return v[2];
}

void ledAktualisieren() {
  unsigned long t = millis();
  bool an;
  if (t < blitzBis) {
    unsigned long p = blitzArt == 1 ? 80 : blitzArt == 2 ? 250 : 40;
    an = (t / p) % 2;
  } else if (timer == LAEUFT) {
    an = true;
  } else if (timer == PAUSE) {
    an = (t / 1000) % 2;
  } else {
    an = false;
  }
  digitalWrite(LED_PIN, an);
}

void quittung(int art, unsigned long dauer) { blitzArt = art; blitzBis = millis() + dauer; }

void senden(const char* geste) {
  bool ok = mqtt.connected() && mqtt.publish(T_TOUCH, geste);
  Serial.printf("[%7.1f s] %s -> %s\n", millis() / 1000.0, geste, ok ? "gesendet" : "NICHT gesendet (kein MQTT)");
  quittung(ok ? (strcmp(geste, "lang") == 0 ? 2 : 1) : 3, ok ? (strcmp(geste, "tipp") == 0 ? 500 : 900) : 1200);
}

void mqttEmpfang(char* topic, byte* daten, unsigned int len) {
  if (strcmp(topic, T_LERN) != 0) return;
  char b[96];
  unsigned int n = len < sizeof(b) - 1 ? len : sizeof(b) - 1;
  memcpy(b, daten, n); b[n] = 0;
  int a = 0, l = 0;
  if (sscanf(b, "%d,%d", &a, &l) < 1) a = 0;
  timer = !a ? KEIN : (l ? LAEUFT : PAUSE);
  Serial.printf("[%7.1f s] Widget meldet: %s\n", millis() / 1000.0,
                timer == KEIN ? "kein Timer" : timer == LAEUFT ? "Timer läuft" : "Pause");
}

void verbinden() {
  static unsigned long letzterVersuch = 0;
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - letzterVersuch > 10000) {
      letzterVersuch = millis();
      Serial.println("WLAN verbinden ...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    return;
  }
  if (!mqtt.connected() && millis() - letzterVersuch > 5000) {
    letzterVersuch = millis();
    Serial.print("MQTT verbinden ... ");
    if (mqtt.connect("schreibtisch-touch", nullptr, nullptr, T_STATUS, 0, true, "offline")) {
      mqtt.publish(T_STATUS, "online", true);
      mqtt.subscribe(T_LERN);
      Serial.println("ok");
    } else {
      Serial.printf("Fehler %d\n", mqtt.state());
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  delay(300);
  Serial.println("\n=== Schreibtisch-Touch ===");
  Serial.println("Ruhewert lernen – Touch-Feld jetzt 2 s NICHT berühren ...");
  float s = 0, w[40];
  for (int i = 0; i < 40; i++) { w[i] = touchMessen(); s += w[i]; delay(50); }
  ruhe = s / 40;
  float abw = 0; for (int i = 0; i < 40; i++) abw += fabsf(w[i] - ruhe);
  rauschen = abw / 40 + 0.3f;
  Serial.printf("Ruhewert: %.1f  (berührt unter %.1f)\n", ruhe, ruhe - abfall());
  if (ruhe < 15) Serial.println("WARNUNG: Ruhewert sehr klein – Kabel zu lang/Fläche zu groß oder Kurzschluss?");

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);   // schnellere Reaktion
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(LOCAL_BROKER_IP, BROKER_PORT);
  mqtt.setCallback(mqttEmpfang);
  mqtt.setKeepAlive(30);
}

void loop() {
  verbinden();
  mqtt.loop();

  unsigned long t = millis();
  float w = touchMessen();

  if (!beruehrt) {
    if (w < ruhe - abfall() && t > sperreBis) {
      if (++untenZaehler >= 2) {                  // 2 Messungen in Folge = echte Berührung
        beruehrt = true; druckStart = t; langGemeldet = false; obenSeit = 0; untenZaehler = 0;
      }
    } else {
      untenZaehler = 0;
      if (w > ruhe * 0.6f) {
        rauschen = rauschen * 0.99f + fabsf(w - ruhe) * 0.01f;   // Rauschen mitlernen
        ruhe = ruhe * 0.995f + w * 0.005f;        // Ruhewert langsam nachführen (Temperatur, Feuchte)
      }
    }
  } else {
    unsigned long dauer = t - druckStart;   // bis zum Loslassen korrigiert (siehe unten)
    if (!langGemeldet && dauer >= LANG_MS) {      // lang: schon beim Halten auslösen
      tippZahl = 0;                               // wartende Tipps verfallen
      senden("lang");
      langGemeldet = true;
    }
    if (w > ruhe - abfall() * 0.5f) { if (!obenSeit) obenSeit = t; }   // vielleicht losgelassen …
    else obenSeit = 0;                                                 // … oder nur ein Ausreißer
    if (obenSeit && t - obenSeit >= LOS_ENTPRELL_MS) {                 // wirklich losgelassen
      dauer = obenSeit - druckStart;
      beruehrt = false;
      sperreBis = t + SPERRE_MS;
      if (!langGemeldet && dauer >= 30 && dauer <= TIPP_MAX_MS) {
        tippZahl++;                                                       // Serie weiterzählen
        tippWartetBis = t + DOPPEL_MS;                                    // und abwarten, ob noch einer kommt
      }
      else if (!langGemeldet) Serial.printf("[%7.1f s] Berührung %lu ms – weder Tippen noch lang, ignoriert\n", t / 1000.0, dauer);
    }
    if (dauer > 15000) {                          // „klemmt“ (z. B. Hand liegt drauf) -> neu einlernen
      beruehrt = false; ruhe = w; rauschen = 1.0f; sperreBis = t + SPERRE_MS;   // aktuellen Wert als Ruhe nehmen
      Serial.println("Dauerberührung > 15 s – Ruhewert neu angepasst");
    }
  }

  // Serie zu Ende (kein weiterer Tipp) -> je nach Anzahl senden
  if (tippZahl > 0 && !beruehrt && t > tippWartetBis) {
    senden(tippZahl == 1 ? "tipp" : tippZahl == 2 ? "doppel" : tippZahl == 3 ? "dreifach" : "vierfach");
    tippZahl = 0;
  }

  static float minW = 9999; if (w < minW) minW = w;   // kleinster Wert seit der letzten Meldung
  if (ROHWERTE_ZEIGEN) {
    static unsigned long letzte = 0;
    if (t - letzte > 1000) {
      letzte = t;
      Serial.printf("roh %.1f · Ruhe %.1f · Schwelle %.1f · Rauschen %.2f · %s\n", w, ruhe, ruhe - abfall(), rauschen, beruehrt ? "BERÜHRT" : "-");
      // Dieselben Werte per MQTT, damit man sie auch ohne USB am Mac sieht (Brücke schreibt sie in diag.txt)
      if (mqtt.connected()) {
        char d[96];
        snprintf(d, sizeof d, "%.1f,%.1f,%.1f,%.2f,%d,%.1f", w, ruhe, ruhe - abfall(), rauschen, beruehrt ? 1 : 0, minW);
        mqtt.publish("haus/schreibtisch/diag", d);
      }
      minW = 9999;
    }
  }

  ledAktualisieren();
  delay(10);
}
