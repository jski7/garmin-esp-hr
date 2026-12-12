# C3_HR — Garmin BLE heart rate → WS2812B

ESP32-C3 PlatformIO firmware that listens for a Garmin watch **Broadcast Heart Rate** signal (standard BLE Heart Rate Service `0x180D`), auto-connects, and drives a **120-pixel WS2812B** strip on **GPIO 4** (60 front + 60 mirrored back).

## Features

- Scans for any BLE device advertising the Heart Rate service (Garmin watch, chest strap, etc.)
- Auto-connect + subscribe to Heart Rate Measurement notifications
- Reconnects automatically on disconnect
- LED color follows HR zone; brightness pulses once per beat
- Soft traveling sine wave along the strip
- Adafruit NeoPixel driver (FastLED’s RMT path often WDT-loops on ESP32-C3)

## Hardware

| Item        | Wiring                          |
|-------------|---------------------------------|
| ESP32-C3    | any DevKit                      |
| WS2812B ×120 | DIN → GPIO **4**, 5V + GND (fold after LED 60) |


Power the strip from a solid 5 V supply if current draw is high; share GND with the ESP32.

## Watch setup

1. On the Garmin: **Settings → Sensors & Accessories → Broadcast Heart Rate**,  
   or during an activity open the controls and start **Broadcast HR**.
2. Power the ESP32; it should find the watch within a few seconds.
3. Serial monitor (`115200`) shows scan / connect / bpm lines.

## Build & flash

```bash
pio run -t upload
pio device monitor
```

## Tuning

Edit [`include/config.h`](include/config.h) for LED pin/count, zone BPM thresholds, and animation depth/speed.
