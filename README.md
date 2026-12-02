# Cargo Container Tilt & Movement Monitor

An **ESP8266 + MPU6050** embedded telemetry and rollover early-warning system for freight cargo containers. The device hosts its own WiFi Access Point and serves a real-time 3D web dashboard directly from flash memory (LittleFS)—requiring no external router or internet connection.

> **Author:** Jeremiah Obikoya  
> **Department:** Computer Engineering, Federal University of Technology, Akure (FUTA)  
> **Project:** 500-Level Final Year Project

---

## Features

- **Offline SoftAP + Web Dashboard:** Creates the `CargoTiltMonitor` WiFi network and serves an interactive dashboard (`index.html`) from ESP8266 LittleFS at `http://192.168.4.1`.
- **Complementary Filter + Adaptive Shock Rejection:** Fuses accelerometer and gyroscope data at ~100 Hz (`delay(10)`) with full 360° roll wrapping (`-180°` to `+180°`). When total acceleration deviates from `1g` by more than `0.30 g` (`SHOCK_ACCEL_DEVIATION_G`), the filter shifts weight from `0.98` (`ALPHA_NORMAL`) to `0.999` (`ALPHA_SHOCK`) so potholes, speed bumps, and vibration do not cause false tilt spikes.
- **Sustained Danger Debounce:** Lateral tilt (`|roll|`) must remain continuously at or above `dangerAngle` for `400 ms` (`SUSTAINED_MS`) before raising `"DANGER"`, preventing transient shocks from triggering alarms.
- **Persistent User Configuration:** Alert thresholds (`warnAngle`, `dangerAngle`) and UI alert preferences (`audioEnabled`, `volume`, `sirenType`, `vibrateEnabled`) are persisted in LittleFS (`/config.json`) via HTTP endpoints.
- **Fixed Hardware Calibration Offsets:** Writes pre-calibrated offsets into the MPU6050 hardware registers at boot (preserving Temperature Compensation bits) so moving vehicles do not need flat-surface calibration at startup.
- **Battery Voltage Monitoring (`A0`):** Uses an 8-sample outlier-trimmed mean and EMA low-pass filter (`alpha = 0.05`) checked at 4 Hz (`250 ms`) to classify power status (`OK`, `LOW`, `CRITICAL`, or `USB`).

---

## Repository Structure

```text
Containers_Tracking/
├── README.md
├── .gitignore
├── firmware/
│   └── cargo_tilt_monitor/
│       ├── cargo_tilt_monitor.ino              # Production ESP8266 firmware
│       └── data/
│           └── index.html                      # LittleFS web dashboard
└── tools/
    ├── MPU6050_Calibration/
    │   └── MPU6050_Calibration.ino             # Hardware offset calibration utility
    ├── cargo_tilt_ResponseTimeChecker/
    │   ├── cargo_tilt_ResponseTimeChecker.ino  # Response-time test firmware
    │   └── data/
    │       └── index.html                      # Dashboard with Group-A trial logger
    └── test_mpu/
        └── test_mpu.ino                        # Standalone MPU6050 diagnostic sketch
```

> **Note:** Arduino IDE requires each `.ino` filename to match its parent sketch folder name, and the ESP8266 LittleFS uploader expects the `data/` directory directly inside that sketch folder.

---

## Hardware & Wiring

### ESP8266 NodeMCU ↔ MPU6050 (I²C, address `0x68`)

| MPU6050 Pin | ESP8266 NodeMCU Pin | Notes |
| :--- | :--- | :--- |
| `VCC` | `3.3V` | Power supply |
| `GND` | `GND` | Common ground |
| `SCL` | `D1` (`GPIO5`) | I²C Clock |
| `SDA` | `D2` (`GPIO4`) | I²C Data |

### Battery Sensing (`A0`)

- Measured through a resistive voltage divider (`R1 = 1 kΩ`, `R2 = 2 kΩ`, divider ratio `2/3`) against the ESP8266 `3.3 V` ADC reference.
- **Thresholds:** `4.20 V` (`100%`), `≤ 3.30 V` (`LOW`), `≤ 3.00 V` (`0%` / `CRITICAL` brownout cutoff).
- If filtered ADC counts are `< 50` (unconnected/grounded `A0`), the firmware reports `USB` (`5.00 V`, `100%`).

---

## Prerequisites & Libraries

Install the **ESP8266** board package in Arduino IDE, then install these libraries via **Sketch → Include Library → Manage Libraries...**:

- `Adafruit MPU6050` (by Adafruit)
- `Adafruit Unified Sensor` (by Adafruit)
- `Adafruit BusIO` (by Adafruit)

To upload `data/index.html` to flash, install the LittleFS uploader for your IDE version:

- **Arduino IDE 1.8.x:** `arduino-esp8266littlefs-plugin`
- **Arduino IDE 2.x:** `arduino-littlefs-upload` VSIX extension

---

## Setup & Deployment

1. **(Optional) Calibrate a new MPU6050:**
   - Open [tools/MPU6050_Calibration/MPU6050_Calibration.ino](tools/MPU6050_Calibration/MPU6050_Calibration.ino), place the sensor on a flat, level surface without touching it, and run it at `115200` baud (30–60 seconds).
   - Copy the printed hardware offset values into `ACCEL_OFFSET_X/Y/Z` and `GYRO_OFFSET_X/Y/Z` in [firmware/cargo_tilt_monitor/cargo_tilt_monitor.ino](firmware/cargo_tilt_monitor/cargo_tilt_monitor.ino).
2. **Upload the web dashboard to LittleFS:**
   - Open [firmware/cargo_tilt_monitor/cargo_tilt_monitor.ino](firmware/cargo_tilt_monitor/cargo_tilt_monitor.ino) in Arduino IDE.
   - Select your ESP8266 board and flash size (with LittleFS enabled), then run the **LittleFS Upload** tool to flash `data/index.html`.
3. **Upload the firmware:**
   - Select the COM port and upload `cargo_tilt_monitor.ino`.
4. **Connect & Monitor:**
   - Join WiFi **`CargoTiltMonitor`** (password: **`12345678`**).
   - Open **`http://192.168.4.1`** in any browser.

---

## HTTP API & Serial Telemetry

### HTTP Endpoints (Port `80`)

| Endpoint | Method | Description |
| :--- | :--- | :--- |
| `/` | `GET` | Serves `index.html` and static assets from LittleFS |
| `/data` | `GET` | Live JSON telemetry: `{"pitch":0.00,"roll":0.00,"tilt":0.00,"alarm":"OK","battery":100,"vBat":4.20,"batStatus":"OK"}` |
| `/config` | `GET` | Returns saved `/config.json` (or active defaults: `warnAngle: 10.0`, `dangerAngle: 15.0`, `audioEnabled: true`, `volume: 80`, `sirenType: "urgent"`, `vibrateEnabled: true`) |
| `/config` | `POST` | Saves the posted JSON configuration to LittleFS `/config.json` and applies thresholds immediately |

### Serial Monitor (`115200` baud)

Prints live telemetry every `200 ms` (5 Hz):

```text
ROLL: 0.42° (LEVEL) | PITCH: -0.15° | TILT: 0.42° | ALARM: OK | BAT: 4.18V (98% - OK) | Accel(g): [0.00, 0.01, 1.00] | Gyro(°/s): [0.0, 0.0]
```

---

## Supporting Tools

- **[tools/MPU6050_Calibration](tools/MPU6050_Calibration/MPU6050_Calibration.ino):** Iteratively tunes MPU6050 hardware offset registers (`±8g`, `±500°/s`, `44 Hz` DLPF, `400 kHz` I²C) for a stationary, level sensor.
- **[tools/cargo_tilt_ResponseTimeChecker](tools/cargo_tilt_ResponseTimeChecker/cargo_tilt_ResponseTimeChecker.ino):** Evaluation variant whose web dashboard ([data/index.html](tools/cargo_tilt_ResponseTimeChecker/data/index.html)) adds a **Group A — Danger Response-Time Trial** panel (up to 10 trials saved in `localStorage`) to measure elapsed time from crossing `dangerAngle` until the ESP8266 reports `"DANGER"`.
- **[tools/test_mpu](tools/test_mpu/test_mpu.ino):** Standalone serial diagnostic outputting raw calibrated acceleration (`m/s²`), angular rate (`rad/s`), and die temperature (`°C`) at 20 Hz (`50 ms`).
