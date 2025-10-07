# ESP32-S3 USB-HID Barcode → 6 MOSFET Channels

Reads USB barcode scanners (keyboard mode) via ESP-IDF HID host and switches up to **6 MOSFET outputs** with per-channel LEDs and auto-off timers. Supports a SPIFFS barcode list and a one-scan **setting barcode mode**.

## Features
- USB HID host (keyboard/mouse) on ESP32-S3
- Map up to 6 barcodes → 6 MOSFET + LED channels
- Auto-off timer per channel (`TRIGGER_MS`)
- SPIFFS persistence: `/spiffs/barcodes.txt`
- **Learn mode**: scan `SETTING`, then scan up to 6 barcodes to store
- Non-blocking LED blink helper

## Hardware
- MCU: ESP32-S3
- MOSFET gate pins: `{2,4,5,6,7,8}`
- LED pins: `{9,10,11,12,13,14}`
- LED_STATE: `GPIO21`
> Adjust arrays `MOSFET_GPIO[]`, `LED_GPIO[]`, and `LED_A_GPIO` to match your PCB.

## Build & Flash
```bash
idf.py set-target esp32s3
idf.py build
idf.py erase_flash flash monitor
