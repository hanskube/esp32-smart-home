# ESP32 Smart Home

A small, fully self-built smart-home system for my student room: three ESP32 nodes, an MQTT broker on my Mac,
and a desktop dashboard that ties everything together. It measures indoor and outdoor climate, runs an outdoor
station on solar power in deep sleep, shows everything on a 128×64 OLED, and lets me control my study timer
by tapping on my desk.

<p align="center">
  <img src="docs/images/oled-pages.png" width="720" alt="OLED pages of the indoor node (rendered with the host simulator)">
</p>

## Highlights

- **Indoor node** – CO₂ (SCD41), light (BH1750), noise level (I²S microphone), motion (PIR) and an OLED with a
  rotating set of pages: home, weather forecast, trend graphs, room-climate score and a **study-mode** page that
  mirrors my desktop study timer. Dual-core design: networking on core 0, sensors and UI on core 1, so the
  display never freezes while Wi-Fi reconnects.
- **Outdoor node on solar power** – BME280 (temperature, humidity, pressure), powered by a 10 W solar panel through
  a Waveshare Solar Power Manager. Wakes from **deep sleep every 2 min**, takes one measurement, and keeps a
  median of 5 samples per 10-minute block in RTC memory. Wi-Fi is only switched on every 10 min (local MQTT) and
  every 30 min (cloud upload with correct timestamps). A **fast reconnect** using the stored channel and BSSID
  brings Wi-Fi up in ~250 ms.
- **Desk touch** – a piece of aluminium foil under a sticker, wired to a capacitive touch pin. Tap / double /
  triple / quadruple tap and long press start, pause, switch subject, change the target time and stop the
  study timer. Adaptive threshold and median filtering make it work even on a noisy, ungrounded USB power supply.
- **Robust data path** – retained MQTT messages, timestamps on every value, and an automatic fallback: if the
  local broker is down, the indoor node fetches the outdoor values from Adafruit IO, and the newer value wins.
- **Host-side OLED simulator** – the display pages are rendered on the PC with the real Adafruit-GFX code, which
  makes layout work fast without flashing the board (images in this README).

## Architecture

```mermaid
flowchart TB
    subgraph OUT["Outdoor node · solar powered, deep sleep"]
        O["ESP32 + BME280"]
    end
    subgraph IN["Indoor node"]
        I["ESP32<br/>SCD41 · BH1750 · I²S mic · PIR"] --> OLED["128×64 OLED"]
    end
    subgraph DESK["Desk touch"]
        D["ESP32 + touch foil"] --> LED["status LED"]
    end

    MQ[("Mosquitto MQTT broker<br/>on the Mac")]
    BR["touch_bridge.py<br/>→ desktop study timer"]
    AIO[("Adafruit IO<br/>cloud graphs")]
    METEO["Open-Meteo<br/>forecast API"]

    O -- "every 10 min" --> MQ
    O -- "every 30 min · HTTPS batch" --> AIO
    I <-- "sensor values ⇄ timer state" --> MQ
    I <-- "values ⇄ fallback, pause switch" --> AIO
    METEO -- "3-day forecast" --> I
    D <-- "gestures ⇄ timer state" --> MQ
    MQ <--> BR
```

More detail in [docs/architecture.md](docs/architecture.md).

## Repository layout

```
firmware/
  indoor-node/    ESP32: SCD41, BH1750, I²S mic, PIR, button, SSD1306 OLED
  outdoor-node/   ESP32: BME280, deep sleep, solar powered
  desk-touch/     ESP32: capacitive touch control for the study timer
mac/              MQTT → desktop bridge for the touch panel (+ LaunchAgent template)
docs/             architecture, MQTT topics, hardware & wiring, power design
```

## Getting started

1. Install [PlatformIO](https://platformio.org/) (VS Code extension).
2. For each node: copy `src/secrets.example.h` to `src/secrets.h` and fill in Wi-Fi, broker IP and (optionally)
   Adafruit IO credentials. `secrets.h` is ignored by git.
3. Open the node folder in VS Code → **Upload**.
4. Run an MQTT broker on your network, e.g. `brew install mosquitto`. The broker must accept connections from the
   LAN (listener on `0.0.0.0`).
5. Optional: the desk-touch bridge (`mac/touch_bridge.py`, needs `pip install paho-mqtt`) turns gestures into lines
   in a command file that any timer app can watch. Configure it with environment variables (`MQTT_HOST`, `MQTT_PORT`,
   `TOUCH_COMMAND_FILE`, optional `UEBERSICHT_WIDGET_ID`) and install it as a LaunchAgent with the template in `mac/`.

All MQTT topics and payload formats are listed in [docs/mqtt-topics.md](docs/mqtt-topics.md),
pin assignments in [docs/hardware.md](docs/hardware.md), and the outdoor power design in [docs/power.md](docs/power.md).

## Study mode

<p align="center">
  <img src="docs/images/oled-study-mode.png" width="560" alt="Study-mode pages on the OLED">
</p>

When a study timer is running on my Mac, the indoor display switches to a large countdown with subject, progress
bar, today's total and the weekly goal (inverted when I am behind). It blinks during breaks, shows “goal reached”
when the time is up, and alternates with a ventilation hint if CO₂ goes above 1000 ppm.

## Notes

- Code comments and serial output are in German; this README and the docs are in English.
- This is a personal project that grew step by step, so some parts are more polished than others.
  Ideas and issues are welcome.

## License

[MIT](LICENSE)

You are free to use this project under the MIT license. If you build on it or use parts of it,
I'd appreciate a short note – just [open an issue](../../issues) or send me a message on GitHub. 🙂
