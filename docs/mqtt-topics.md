# MQTT topics

All local topics start with `haus/` (German for *house*). “retained” = the broker keeps the last value, so a node
that reconnects sees the current state immediately.

## Outdoor node → broker

| Topic | Payload | Retained |
|---|---|---|
| `haus/aussen/temp` | °C, 2 decimals | ✓ |
| `haus/aussen/feuchte` | relative humidity %, 2 decimals | ✓ |
| `haus/aussen/luftdruck` | hPa | ✓ |
| `haus/aussen/stand` | Unix time of the measurement block | ✓ |

Adafruit IO feeds (HTTPS batch upload): `temp-aussen`, `feuchte-aussen`, `luftdruck-aussen`.

## Indoor node → broker / Adafruit IO

| Local topic | Adafruit IO feed | Payload |
|---|---|---|
| `haus/innen/co2` | `co2` | ppm (5 min mean) |
| `haus/innen/temp` | `temp-innen` | °C (15 min mean) |
| `haus/innen/feuchte` | `feuchte-innen` | % (15 min mean) |
| `haus/innen/licht` | `licht-innen` | lux (5 min mean) |
| `haus/innen/lautstaerke` | `lautstaerke-aussen`¹ | relative dB (5 min mean) |
| `haus/innen/regen` | `regen-wahrscheinlichkeit` | rain probability % (from the forecast) |
| `haus/innen/pause` (retained) | – | `1` display paused, `0` active |

¹ historic feed name, kept so old graphs continue.

## Indoor node ← subscriptions

| Topic | Source | Payload |
|---|---|---|
| `haus/aussen/#` | outdoor node | see above |
| `<user>/feeds/temp-aussen/json`, `…/feuchte-aussen/json` | Adafruit IO | value + `created_at` (fallback path) |
| `<user>/feeds/pause` | Adafruit IO | `0` = paused, `1` = active |
| `haus/lern/timer` (retained) | desktop widget | `a,l,SUBJECT,ts,rest_s,goal_min,today_min,week_min,weekgoal_min,weekdue_min` or `0` |
| `haus/gesund/score` (retained) | desktop widget | `score,score7,sleep_min,ts` |

## Desk touch

| Topic | Direction | Payload |
|---|---|---|
| `haus/schreibtisch/touch` | ESP → broker | `tipp` · `doppel` · `dreifach` · `vierfach` · `lang` |
| `haus/schreibtisch/status` (retained, LWT) | ESP → broker | `online` / `offline` |
| `haus/schreibtisch/diag` | ESP → broker | `raw,baseline,threshold,noise,touched,min` once per second |
| `haus/lern/timer` | broker → ESP | timer state for the LED (see above) |
