#!/usr/bin/env python3
"""
touch_bridge.py – MQTT bridge between the desk-touch ESP32 and a desktop study timer.

Listens on  haus/schreibtisch/touch  for the gestures sent by the ESP
(tipp = tap, doppel = double, dreifach = triple, vierfach = quadruple, lang = long press)
and appends one line per gesture to a command file, e.g.

    tipp|2026-12-09T17:30:12.345+01:00
    lang|2026-12-09T17:55:03.120+01:00

Any app can watch that file and react (start / pause / next subject / change target / stop).
My own timer is an Übersicht desktop widget, which is not part of this repository.

Configuration (environment variables, all optional):
    MQTT_HOST              broker host            (default: localhost)
    MQTT_PORT              broker port            (default: 1883)
    TOUCH_COMMAND_FILE     command file to append (default: ~/study-timer/commands.txt)
    UEBERSICHT_WIDGET_ID   if set, this Übersicht widget is refreshed after every gesture

Run:          python3 touch_bridge.py          (needs: pip install paho-mqtt)
Autostart:    see launchagent-touch-bridge.plist
"""
import fcntl
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import paho.mqtt.client as mqtt

LERNEN = Path(os.environ.get("TOUCH_COMMAND_FILE", str(Path.home() / "study-timer" / "commands.txt")))
LOG = Path(__file__).resolve().parent / "bruecke.log"
TOPIC = "haus/schreibtisch/touch"
TOPIC_DIAG = "haus/schreibtisch/diag"     # Rohwerte vom ESP (roh,ruhe,schwelle,rauschen,beruehrt,min) – zur Fehlersuche
DIAG = Path(__file__).resolve().parent / "diag.log"
TON = True          # kurzer Bestätigungston am Mac
WIDGET_ID = os.environ.get("UEBERSICHT_WIDGET_ID", "")   # optional
WIDGET_REFRESH = f'tell application id "tracesOf.Uebersicht" to refresh widget id "{WIDGET_ID}"'
TOENE = {"tipp": "/System/Library/Sounds/Tink.aiff", "doppel": "/System/Library/Sounds/Pop.aiff", "dreifach": "/System/Library/Sounds/Pop.aiff", "vierfach": "/System/Library/Sounds/Pop.aiff", "lang": "/System/Library/Sounds/Glass.aiff"}


def broker():
    """MQTT broker from the environment, default localhost:1883."""
    return os.environ.get("MQTT_HOST", "localhost"), int(os.environ.get("MQTT_PORT", "1883"))


def log(text):
    zeile = f"{datetime.now():%Y-%m-%d %H:%M:%S}  {text}"
    print(zeile, flush=True)
    try:
        with LOG.open("a") as f:
            f.write(zeile + "\n")
        if LOG.stat().st_size > 200_000:          # Log klein halten: auf die letzten Zeilen kürzen
            LOG.write_text("\n".join(LOG.read_text().splitlines()[-500:]) + "\n")
    except OSError:
        pass


def diag_merken(text):
    """Letzte ~10 min Rohwerte in diag.log (zum Nachschauen, auch ohne USB-Monitor)."""
    try:
        with DIAG.open("a") as f:
            f.write(f"{datetime.now():%H:%M:%S} {text}\n")
        if DIAG.stat().st_size > 60_000:
            DIAG.write_text("\n".join(DIAG.read_text().splitlines()[-600:]) + "\n")
    except OSError:
        pass


def bei_nachricht(_c, _u, msg):
    if msg.topic == TOPIC_DIAG:
        diag_merken(msg.payload.decode(errors="ignore"))
        return
    geste = msg.payload.decode(errors="ignore").strip().lower()
    if geste not in ("tipp", "lang", "doppel", "dreifach", "vierfach"):
        log(f"unbekannt: {geste!r}")
        return
    zeit = datetime.now().astimezone().isoformat(timespec="milliseconds")
    try:
        LERNEN.parent.mkdir(parents=True, exist_ok=True)
        with LERNEN.open("a") as f:
            f.write(f"{geste}|{zeit}\n")
        log(f"{geste} -> {LERNEN.name}")
        # Widget sofort neu laden lassen, statt auf den nächsten 5-s-Takt zu warten
        if WIDGET_ID:
            subprocess.Popen(["osascript", "-e", WIDGET_REFRESH], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if TON:
            subprocess.Popen(["afplay", TOENE[geste]], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError as e:
        log(f"FEHLER beim Schreiben von {LERNEN}: {e}")


def bei_verbindung(c, _u, _f, rc, _p=None):
    log(f"MQTT verbunden (rc={rc}), höre auf {TOPIC}")
    c.subscribe(TOPIC)
    c.subscribe(TOPIC_DIAG)


def nur_einmal():
    """Läuft schon eine Brücke (z. B. Terminal + Autostart), wartet diese hier, bis die andere endet.
    Zwei gleichzeitig würden jeden Tipp doppelt eintragen (Start + sofort Pause)."""
    f = open("/tmp/touch_bruecke.lock", "w")
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        log("Es läuft schon eine Brücke – warte, bis sie beendet wird ...")
        fcntl.flock(f, fcntl.LOCK_EX)
        log("Andere Brücke beendet – übernehme.")
    return f


def main():
    sperre = nur_einmal()  # noqa: F841  (Datei offen halten = Sperre halten)
    host, port = broker()
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"touch-bruecke-{os.getpid()}")
    c.on_message = bei_nachricht
    c.on_connect = bei_verbindung
    c.reconnect_delay_set(1, 30)
    while True:
        try:
            c.connect(host, port, 30)
            c.loop_forever(retry_first_connection=True)
        except KeyboardInterrupt:
            sys.exit(0)
        except Exception as e:
            log(f"Broker {host}:{port} nicht erreichbar ({e}) – neuer Versuch in 10 s")
            time.sleep(10)


if __name__ == "__main__":
    main()
