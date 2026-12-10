# Outdoor node – power design

Goal: run from a small solar panel and survive about a week of bad weather in winter, without buying extra parts.

## Strategy

| Measure | Why |
|---|---|
| **Deep sleep** between measurements (wake every 120 s) | the ESP32 is only awake for a fraction of a second most of the time |
| **Wi-Fi only every 10 min** (local MQTT) and every 30 min (cloud) | Wi-Fi is by far the largest consumer; previously the node connected after every measurement |
| **Fast reconnect** with stored channel + BSSID | connection in ~250 ms instead of a full scan |
| **Median of 5 samples per 10-min block**, kept in RTC memory | same data quality with far fewer radio sessions |
| **Batch upload** with real timestamps | one HTTPS session for several data points |
| CPU at 80 MHz, BME280 in forced mode | lower active current, sensor sleeps between readings |

## Wake-up cycle

```
every 2 min      wake → measure (BME280 forced) → store in RTC → sleep
every 10 min     … + Wi-Fi on → median of block → MQTT (retained) → Wi-Fi off
:00 and :30      … + NTP sync → HTTPS batch upload to Adafruit IO (created_at = block centre)
```

## Energy budget

Rough form of the calculation (per day):

```
E_day = N_wake · t_wake · I_awake  +  N_wifi · t_wifi · I_wifi  +  24 h · I_sleep
```

with `N_wake = 720`, `N_wifi = 144` (local) + extra time for the 48 cloud uploads.

| Quantity | Value |
|---|---|
| Wi-Fi connect (fast path) | ~250 ms (measured) |
| Current while awake / with Wi-Fi / in deep sleep | *to be measured* |
| Battery capacity | *to be added* |

> On a DevKit board the deep-sleep current is dominated by the USB-UART chip, the voltage regulator and the power
> LED rather than by the ESP32 itself. Measuring it (and possibly removing the power LED) is the next step.
