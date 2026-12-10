# Architecture

## Overview

Three ESP32 nodes talk to a local **Mosquitto** broker running on a Mac. A few values are additionally mirrored to
**Adafruit IO**, which gives free cloud graphs and acts as a fallback when the Mac is off.

| Node | Role | Power | Network pattern |
|---|---|---|---|
| **indoor-node** | sensors + OLED dashboard at the window | USB | always connected (local MQTT + Adafruit IO) |
| **outdoor-node** | weather station on the balcony | solar + Li-ion | deep sleep, Wi-Fi every 10 / 30 min |
| **desk-touch** | touch control for the study timer | USB | always connected (local MQTT) |

## Indoor node

- **Two cores, no blocking:** `netTask` (core 0) handles Wi-Fi, NTP, both MQTT connections and the weather API.
  `loop()` (core 1) reads sensors, drives the PIR night light, the button and the display. A third task reads the
  I²S microphone. Shared values are protected with critical sections / a mutex; outgoing MQTT messages go through a
  queue, so a slow network never freezes the display.
- **Smoothing:** one average per minute, then a sliding mean (temperature and humidity 15 min, CO₂ / light / noise
  5 min). The display shows live values, the cloud gets the smoothed ones.
- **Pages:** *Home* (clock, CO₂, indoor/outdoor temperature and humidity), *Weather* (3-day forecast from
  Open-Meteo), *Trend* (history graphs), *Score* (room-climate score next to a health score sent from the Mac) and
  *Study mode* (large countdown mirrored from the desktop timer). Warnings (e.g. CO₂ ≥ 1000 ppm) invert and blink.
- **Night mode** dims the OLED; a “pause” switch (Adafruit IO feed, set e.g. by an iPhone sleep-focus automation)
  turns it off completely.
- **Outdoor values from two sources:** local MQTT (retained) and Adafruit IO (`/json` topics include the
  measurement time). Every value carries a timestamp and the newer one wins, so the display keeps working when
  either path is down. Values older than 65 min are shown as “alt” (stale).

## Outdoor node

- Wakes from deep sleep every **120 s**, aligned to the clock, measures once (BME280 forced mode, 4× oversampling)
  and goes back to sleep.
- Keeps 5 samples per **10-minute block** in RTC memory and stores the **median** of each block (robust against
  single outliers). Up to 24 unsent blocks are buffered.
- **Every 10 min:** Wi-Fi on → publish the newest block to the local broker (retained) → off. Three connection
  attempts, one retry two minutes later.
- **At :00 and :30:** additionally NTP sync and an HTTPS **batch upload** to Adafruit IO with `created_at` set to the
  middle of each block, so the cloud graph has the true measurement times.
- **Fast reconnect:** Wi-Fi channel and BSSID are kept in RTC memory, which skips the scan.
- **Maintenance mode:** after a power-on / reset (not a deep-sleep wake) the node stays awake for 3 min and sends
  immediately – useful for flashing and debugging.
- Power design: see [power.md](power.md).

## Desk touch

- A piece of aluminium foil (or copper tape) under tape on the desk, connected by one wire to a capacitive touch pin.
- **Gestures:** 1× tap, 2×, 3×, 4× (counted within 350 ms) and long press (≥ 1.2 s) are sent as
  `tipp`, `doppel`, `dreifach`, `vierfach`, `lang`.
- **Robust detection:** median of 5 readings per sample, baseline that slowly follows temperature/humidity, an
  adaptive threshold (≥ 8 % drop and ≥ 6× the measured noise), two consecutive samples to count as “touched” and
  90 ms to count as “released”. This was necessary because on an ungrounded wall adapter the signal is weaker and
  full of short spikes.
- The on-board LED shows the timer state it receives back (on = running, slow blink = break, off = no timer).
- `mac/touch_bridge.py` turns the gestures into commands for my desktop widget (start / pause / next subject /
  change target time / stop) and triggers an immediate widget refresh. The widget itself is a private dashboard and
  not part of this repository.
