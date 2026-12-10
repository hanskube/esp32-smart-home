# Hardware & wiring

All nodes use a standard **ESP32 DevKit (ESP32-WROOM-32)**. I²C runs on **SDA 21 / SCL 22**.

## Indoor node

| Part | Interface | ESP32 pin |
|---|---|---|
| Sensirion **SCD41** (CO₂, T, RH) | I²C | 21 / 22 |
| **BH1750** light sensor | I²C | 21 / 22 |
| **SSD1306** OLED 128×64 (addr. 0x3C) | I²C | 21 / 22 |
| I²S MEMS microphone | I²S | SCK 14 · WS 15 · SD 32 |
| PIR motion sensor | digital in | 27 |
| Night-light LED (via MOSFET) | PWM | 26 |
| Push button (pause / page) | digital in | 33 |

> Note: the common red “MOS module” uses an **IRF520**, which does not switch fully at 3.3 V gate voltage.
> Use a logic-level MOSFET such as **IRLZ44N** / AO3400 or a D4184 module.

## Outdoor node

| Part | Interface | ESP32 pin |
|---|---|---|
| **BME280** (addr. 0x76) | I²C | 21 / 22 |
| Waveshare **Solar Power Manager (D)** | 5 V output → ESP32 5 V / VIN | – |
| Solar panel 18 V / 10 W | → Solar Power Manager input | – |

The 5 V output of the Solar Power Manager stays on while the ESP32 is in deep sleep (verified with a 30-minute
self-reporting test sketch that woke up every minute and reported over MQTT).

## Desk touch

| Part | ESP32 pin |
|---|---|
| Touch surface (aluminium foil / copper tape, ~4×4 cm, covered with tape) | GPIO 4 (T0) |
| Status LED | on-board LED, GPIO 2 |

Tips: use **one continuous wire** (no chain of jumper wires), keep it away from USB/power cables, and cover the foil
with tape – this also protects the pin from static discharges. Optionally add a 1–10 kΩ series resistor.
