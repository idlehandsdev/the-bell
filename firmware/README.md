# Firmware (ESP32-S3)

Arduino sketch for the **v1.0** board (`muon_bell_one/`). v2.0 pin changes will follow once v2.0 boards are built.

## Build and flash

- **Arduino-ESP32 core:** tested with 4.0.0.
- **Board:** ESP32S3 Dev Module, **Flash Size: 8MB**, **Partition Scheme: 8M with spiffs (3MB APP/1.5MB SPIFFS)** (default_8MB, two OTA slots), **USB CDC On Boot: Enabled**.
- **No third-party libraries:** only `WiFi`, `WebServer`, `ESPmDNS`, `Preferences`, `HTTPClient`, `HTTPUpdate` and `ArduinoOTA` from the core.
- **First flash:** short the BOOT jumper (JP1) while plugging in USB-C, then upload.

With arduino-cli:
```
arduino-cli compile --fqbn "esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=8M,PartitionScheme=default_8MB" muon_bell_one
arduino-cli upload  --fqbn "esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=8M,PartitionScheme=default_8MB" -p /dev/ttyACM0 muon_bell_one
```

## First boot

1. It makes a Wi-Fi hotspot **MUON-BELL**, password **muonbell**.
2. Join it, open `http://192.168.4.1`, and enter your home Wi-Fi details.
3. It reboots onto your network at **http://muonbell.local**.

## The web page

- **Live view:** A, B and A·B (muon) rates, a 10-second hit raster, and the console.
- **Threshold:** set it by hand, or run **SWEEP** to find a value just above the noise.
- **Self-test:** noise floor, dark counts and LED light leak.
- **Bell:** on/off, ring every N muons, min gap (also limits the flash), swing angle, wiggles, stroke time and dwell.
- **LEDs and sound:** red ticks for single hits, the teal muon flash, piezo clicks.
- **Wi-Fi modes:** SLEEPY (modem sleep, wakes when the page is open), ALWAYS ON, or OFF WHEN IDLE (BOOT wakes it).
- **Diagnostics:** A/B ordering, A-B timing, glitches rejected, Wi-Fi signal.

## Pin map (v1.0)

| Function | GPIO |
|---|---|
| HIT_A / HIT_B (peak-held comparator outputs) | IO4 / IO5 |
| Threshold PWM (RC to both comparators) | IO6 |
| Battery sense (VBAT/2) | IO7 |
| Bias enable (MIC2288) | IO18 |
| LEDs R / G / B (via MOSFETs) | IO38 / IO39 / IO40 |
| Servo | IO41 |
| Piezo (bridge) | IO2 / IO1 |

## Updating the firmware

**Over USB:** flash it the same way as the first time.

**Over Wi-Fi from your browser (no server needed):**
1. Get `firmware.bin`: download it from this repo's [Releases](../../releases), or build it yourself with `arduino-cli compile ... --output-dir build` and take `build/muon_bell_one.ino.bin`.
2. Open `http://muonbell.local`, scroll to **FIRMWARE**, pick the file and press **UPLOAD .bin**.
3. The bell turns the bias off, flashes the new firmware, and reboots. Your settings and stats are kept.

## Self-hosted update server (advanced, optional)

The **CHECK FOR UPDATE** button pulls `version.json` and `firmware.bin` from an HTTP server you run on your own network. It's off by default. To turn it on, create `muon_bell_one/local_config.h` (it's git-ignored):
```c
#define MUON_UPDATE_HOST "http://192.168.1.50:8000"
```
`version.json` looks like `{"version": 24, "notes": "..."}`. Bump `FW_VERSION` in `version.h` for each build.
