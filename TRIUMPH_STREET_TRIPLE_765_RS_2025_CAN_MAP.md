# 2025 Triumph Street Triple 765 RS — Open CAN Bus Telemetry Map

> **Vehicle:** 2025 Triumph Street Triple 765 RS (Euro 5)  
> **Diagnostic Port:** Red 6-pin Euro 5 connector under the pillion seat (via Euro 5 6-pin → 16-pin OBD-II adapter cable)  
> **Bus Parameters:** Standard 11-bit High-Speed CAN (`500 kbps`, ISO 15765-4 / ELM `ATSP6`)  
> **Access Model:** **100% open passive broadcast** — no diagnostic gateway blocking, no polling required, and **zero bytes transmitted** onto the bike's CAN bus.

This document shares empirically decoded CAN bus arbitration IDs, byte layouts, bitmasks, scaling formulas, and practical sniffing notes collected on a stock 2025 Triumph Street Triple 765 RS (likely applicable to 2023–2025 MY24/MY25 Euro 5 765 R / RS / Moto2 models, though always verify on your own bike).

> **Safety Disclaimer:** All decoding below is **strictly read-only / listen-only**. Never transmit arbitrary frames onto a motorcycle's live CAN bus while riding, and disable automatic CAN formatting / flow-control ACKs (`ATCAF0`, `ATCFC0`) when monitoring with an ELM327 / STN adapter.

---

## 1. Quick-Reference Decoded Channel Table

All verified frames use **8-byte payloads (`DLC = 8`)** and **Little-Endian (`LE`)** multi-byte integers unless noted otherwise.

| CAN ID | Rate | Subsystem | Verified Signals |
| :--- | ---: | :--- | :--- |
| **`0x274`** | ~200 Hz | Continental 6-Axis IMU | Factory fused lean angle (`deg`, `-` Left / `+` Right) + validity bit |
| **`0x275`** | ~200 Hz | Continental 6-Axis IMU | 3-axis angular rate / gyroscope (Roll, Pitch, Yaw in `°/s`) |
| **`0x276`** | ~200 Hz | Continental 6-Axis IMU | 3-axis linear acceleration (Lon, Lat, Vert in `m/s²`) |
| **`0x208`** | ~100 Hz | ABS / Wheel Speeds | Separate Front & Rear wheel speeds + Track Rear-ABS-Off flag |
| **`0x209`** | ~100 Hz | ABS / Hydraulics | Alternate Front hydraulic brake pressure (redundant with `0x210`) |
| **`0x210`** | ~100 Hz | ABS / Hydraulics | **Analog Front & Rear hydraulic brake pressure** (`0.01 bar/LSB`) |
| **`0x518`** | ~100–120 Hz | ECU Powertrain | Alternate RPM & Vehicle Speed (redundant with `0x530`) |
| **`0x530`** | ~100 Hz | ECU Powertrain | Engine RPM (`0.25 RPM/LSB`), Vehicle Speed (`0.1 km/h/LSB`), **Rider Twist-Grip (`APS`)** |
| **`0x570`** | ~100 Hz | ECU Throttle / Switches | **Actual ECU Throttle Blade (`TPS`)**, Brake Light Switch, Clutch Switch, Engine Running flag |
| **`0x540`** | ~10 Hz | Chassis / Gearbox | Exact Gear (`0=N, 1..6`), **Kickstand Down Switch** |
| **`0x550`** | ~10 Hz | Rider Aids / Dash | **Traction Control (`TC`) Active**, Ride Mode (`RAIN`/`ROAD`/`SPORT`/`TRACK`), Battery Voltage, Fuel Bars |
| **`0x58A`** | ~14 Hz | ABS Intervention | **Separate Front ABS Active & Rear ABS Active** flags + High-G braking bit |

---

## 2. Detailed Frame-by-Frame Specifications

Byte indices are zero-based (`b0` through `b7`). `u16_le(bN, bN+1)` denotes an unsigned 16-bit Little-Endian integer: `bN | (bN+1 << 8)`.

### `0x274` — Factory Continental Fused Lean Angle (~200 Hz, DLC 8)
* **Bytes `b0..b1` (`u16_le`):** Fused bike roll / lean angle.
  * **Zero offset:** `32768` (`0x8000`)
  * **Scale:** `177.78 LSB/deg` (i.e. `lean_deg = (raw - 32768) / 177.78`)
  * **Sign convention:** Negative (`-`) = **Left** lean, Positive (`+`) = **Right** lean.
  * **Verification:** Cross-checked against static gravity `atan2(ay, az)` from `0x276` across 1,836 frames with a **`0.113°`** mean residual.
* **Byte `b2`, bit 6 (`0x40`):** Invalid / IMU initializing sentinel.
  * Valid when `(b2 & 0x40) == 0`. During power-on boot before IMU lock, `b0..b2` reads `00 80 40`.

### `0x276` — Factory 6-Axis IMU 3-Axis Accelerometer (~200 Hz, DLC 8)
* **Bytes `b0..b5`:** Three packed 12-bit Little-Endian signed-offset channels (`offset = 2048`):
  * **Longitudinal (`Ax`):** `w0 = ((b1 & 0x0F) << 8) | b0` → `ax_mps2 = (w0 - 2048) * 0.025`
  * **Lateral (`Ay`):** `w1 = ((b3 & 0x0F) << 8) | b2` → `ay_mps2 = (w1 - 2048) * 0.025`
  * **Vertical (`Az`):** `w2 = ((b5 & 0x0F) << 8) | b4` → `az_mps2 = (w2 - 2048) * 0.025`
* **Scale:** `0.025 m/s²/LSB` (measured static `1.00 G ≈ 389.8 LSB`).
* **Validity sentinel:** During IMU init/fault, each 16-bit word reads `0x4FFF` (upper nibble `!= 0`). Treat the frame as valid only when `(b1 >> 4) == 0 && (b3 >> 4) == 0 && (b5 >> 4) == 0`.

### `0x275` — Factory 6-Axis IMU 3-Axis Gyroscope (~200 Hz, DLC 8)
* **Bytes `b0..b5`:** Three packed 12-bit Little-Endian signed-offset channels (`offset = 2048`):
  * **Roll Rate (`Gx`):** `w0 = ((b1 & 0x0F) << 8) | b0` → `gx_dps = (w0 - 2048) * 0.075`
  * **Pitch Rate (`Gy`):** `w1 = ((b3 & 0x0F) << 8) | b2` → `gy_dps = (w1 - 2048) * 0.075`
  * **Yaw Rate (`Gz`):** `w2 = ((b5 & 0x0F) << 8) | b4` → `gz_dps = (w2 - 2048) * 0.075`
* **Scale:** `~0.075 °/s/LSB`.
* **Validity sentinel:** Same as `0x276` — ignore frames where upper nibble of `b1`, `b3`, or `b5` is non-zero (`0x4FFF` init state).

### `0x208` — Separate Front & Rear Wheel Speeds + ABS Mode (~100 Hz, DLC 8)
* **Bytes `b0..b1` (`u16_le`):** Front wheel speed.
  * Empirical scale: `~120.2 LSB / (km/h)` → `front_mps = raw / 432.72` (exact constant varies slightly with tire wear/pressure; calibrate against GPS if sub-1% precision is needed).
* **Bytes `b2..b3` (`u16_le`):** Rear wheel speed.
  * Empirical scale: `~122.1 LSB / (km/h)` → `rear_mps = raw / 439.56`
* **Byte `b4`, bit 5 (`0x20`):** Track Mode Rear-ABS-Off indicator (`(b4 & 0x20) != 0` when Rear ABS is disabled in Track mode; `0x10` in normal street modes).
* **Byte `b4`, bit 7 (`0x80`):** ABS power-on self-test lamp (clears once rolling).
* **Telemetry tip:** Comparing `rear_mps` vs. `front_mps` lets you spot both **rear wheelspin / slide** and **front-wheel lift (wheelie)** directly from CAN!

### `0x210` — Analog Front & Rear Hydraulic Brake Pressure (~100 Hz, DLC 8)
* **Bytes `b0..b1` (`u16_le`):** Front master cylinder / ABS hydraulic pressure.
  * **Scale:** `0.01 bar/LSB` (`1 kPa/LSB`) → `front_bar = raw * 0.01`
  * Empirically observed range: `0.00 bar` released → `~43.6+ bar` hard stop.
* **Bytes `b2..b3` (`u16_le`):** Rear hydraulic brake pressure.
  * **Scale:** `0.01 bar/LSB` (`1 kPa/LSB`) → `rear_bar = raw * 0.01`
  * Empirically observed range: `0.00 bar` released → `~55.8+ bar` hard rear pedal.
* *Note:* `0x209` (`b2..b3`, `u16_le * 0.01 bar`) duplicates Front brake pressure only; `0x210` gives **both Front and Rear** in one frame.

### `0x530` — Engine RPM, Vehicle Speed & Rider Twist-Grip (`APS`) (~100 Hz, DLC 8)
* **Bytes `b0..b1` (`u16_le`):** Engine speed.
  * **Scale:** `0.25 RPM/LSB` → `rpm = raw * 0.25`
  * Verified: `~1,317 RPM` warm idle, redline `12,650 RPM`.
* **Bytes `b2..b3` (`u16_le`):** ECU vehicle speed.
  * **Scale:** `0.1 km/h/LSB` → `speed_kmh = raw * 0.1` (or `speed_mps = raw / 36.0`)
  * Verified within `0.4%` against official MY24/25 765 RS primary/gear/final-drive ratios (`76/41 × gear × 48/15`) across gears 2–6.
* **Bytes `b6..b7` (11-bit packed):** **Accelerator Position Sensor (`APS`) — rider wrist twist-grip demand.**
  * Formula: `aps_raw = ((b7 << 8) | b6) >> 5`
  * Range: `0 .. 677` → `aps_pct = clamp((aps_raw / 677.0) * 100.0, 0, 100)`
  * Works identically both with engine OFF (ignition ON) and at full wide-open throttle (`WOT`).
* *Note:* `0x518` (`b0..b1` RPM, `b2..b3` speed) mirrors RPM and vehicle speed at ~100–120 Hz without `APS`.

### `0x570` — Actual ECU Throttle Blade (`TPS`) + Brake & Clutch Switches (~100 Hz, DLC 8)
* **Bytes `b0..b1` (low 10 bits):** **Actual Ride-by-Wire Throttle Butterfly Position (`TPS`)**.
  * Formula: `tps_raw = ((b1 & 0x03) << 8) | b0`
  * Engine-running bit: `(b1 & 0x10) != 0` (ignore `tps_raw` when engine is OFF; idle sits at `~5`, WOT reaches `~823`).
  * Scale (when running): `tps_pct = clamp(((tps_raw - 5.0) / (823.0 - 5.0)) * 100.0, 0, 100)`
  * **Why having both `APS` (`0x530`) and `TPS` (`0x570`) is huge:** Whenever **Traction Control (`TC`)** cuts power or the **Quickshifter (`QS`)** chops torque on an upshift, you can literally watch `APS` stay steady at rider demand while the ECU slams `TPS` down toward `0%` for `~80–120 ms`!
* **Byte `b1`, bit 6 (`0x40`):** Brake light switch (`1` = front or rear brake switch closed).
* **Byte `b1`, bit 7 (`0x80`):** Clutch lever switch (`1` = clutch pulled; often pairs with `0x08`).

### `0x540` — Gear Position & Kickstand Switch (~10 Hz, DLC 8)
* **Byte `b0`, upper nibble (`b0 >> 4`):** Current gearbox gear (`0 = Neutral`, `1..6 = Gears 1–6`).
* **Byte `b0`, bit 3 (`0x08`):** Sidestand / kickstand switch (`(b0 & 0x08) != 0` means **Kickstand DOWN**).
  * Handy for automatically gating out parked sidestand lean angles (`~12–15°`) from riding telemetry summaries!

### `0x550` — Traction Control Active, Ride Mode, Battery & Fuel (~10 Hz, DLC 8)
* **Byte `b3`:** Fuel gauge level (`0..8` bars).
* **Byte `b4`:** System battery voltage (`b4 * 0.1 V`; e.g., `0x8A = 13.8 V` charging, `0x66 = 10.2 V` cranking).
* **Byte `b6`:** **Traction Control (`TC`) Intervention Flag**.
  * `b6 == 0x03` → **TC Active** (verified with zero false positives across >12,000 normal riding frames and clean triggers during intentional loose-surface rear wheelspin).
* **Byte `b7`:** Active Ride Mode (`[TC_level | Throttle_Map]` hex nibbles):
  * `0x11` = **RAIN**
  * `0x32` = **ROAD**
  * `0x33` = **SPORT**
  * `0x44` = **TRACK** (or Rider configured to Track TC/Map)

### `0x58A` — Front & Rear ABS Active Flags (~14 Hz, DLC 8)
* **Byte `b0`, bit 3 (`0x08`):** **Rear ABS Active** (verified on intentional rear lockups).
* **Byte `b0`, bits 0–1 (`0x03`):** **Front ABS Active** (`0x01` / `0x02`, often accompanied by bit 4 `0x10`; verified on hard front ABS triggers).
* **Byte `b0`, bit 6 (`0x40`):** High-G / combined braking event flag (e.g., `0x48` / `0x4B`).

---

## 3. Complete Bus Inventory (Including Undecoded / Secondary IDs)

During unfiltered bus captures on the 2025 Street Triple 765 RS, **17 continuous IDs** and **3 sparse/event IDs** were observed on the 500 kbps HS-CAN bus:

| CAN ID | Approx. Rate | DLC | Status / Notes |
| :--- | ---: | ---: | :--- |
| `0x208` | 100 Hz | 8 | Decoded — Front & Rear wheel speeds + Track Rear-ABS-Off |
| `0x209` | 100 Hz | 8 | Decoded — Redundant Front hydraulic brake pressure (`b2..b3`) |
| `0x210` | 100 Hz | 8 | Decoded — Front & Rear hydraulic brake pressure |
| `0x274` | 200 Hz | 8 | Decoded — Continental fused lean angle |
| `0x275` | 200 Hz | 8 | Decoded — Continental 3-axis gyroscope |
| `0x276` | 200 Hz | 8 | Decoded — Continental 3-axis accelerometer |
| `0x277` | 100 Hz | 8 | Observed (Continental IMU companion status/heartbeat; mostly zeros at rest) |
| `0x518` | ~110 Hz | 8 | Decoded — Redundant RPM & Vehicle Speed |
| `0x530` | 100 Hz | 8 | Decoded — RPM, Vehicle Speed, Rider Grip `APS` |
| `0x540` | 10 Hz | 8 | Decoded — Gear & Kickstand Switch |
| `0x550` | 10 Hz | 8 | Decoded — TC Active, Ride Mode, Battery Voltage, Fuel Bars |
| `0x565` | 10 Hz | 8 | Undecoded — Likely dash / coolant / ambient / odometer group |
| `0x567` | 20 Hz | 8 | Undecoded — Likely dash / indicator / switch status group |
| `0x569` | 10 Hz | 8 | Undecoded — Likely dash / engine temp / service group |
| `0x570` | 100 Hz | 8 | Decoded — Actual ECU Throttle Blade `TPS`, Brake Switch, Clutch Switch |
| `0x589` | 10 Hz | 8 | Undecoded — ABS / chassis status companion frame |
| `0x58A` | 14 Hz | 8 | Decoded — Front & Rear ABS Active flags |
| `0x590`, `0x591`, `0x593` | Event | 7–8 | Sparse / boot-only or event-triggered frames |

*(If you decode coolant temp, intake air temp, turn signals, or odometer inside `0x565` / `0x567` / `0x569` / `0x589`, feel free to share back with the community!)*

---

## 4. Practical Sniffing Guide & Adapter Bandwidth Math

### Total Unfiltered Bus Load
All 17 continuous IDs combined broadcast at **~1,400–1,500 frames per second (fps)**.

### Using an OBDLink MX+ / STN2255 Adapter (Bluetooth Classic SPP)
The **OBDLink MX+** (STN2255) is plug-and-play with zero wiring, **but** its internal STN-to-Bluetooth serial bridge runs at `115,200 bps` and outputs `~20 ASCII bytes` (`200 bits`) per CAN frame:

$$\frac{115{,}200\text{ bits/s}}{200\text{ bits/frame}} = 576\text{ frames/second sustained ceiling}$$

* If you send `STMA` (Monitor All) without hardware filtering, the adapter will immediately overflow (`BUFFER FULL`).
* **Solution:** Use the STN chip's hardware **Pass Filters (`STFAP`)** plus **`STM`** so the STN microcontroller drops unwanted IDs in hardware *before* the Bluetooth link, keeping total rate safely below `~576 fps`!
* **Important:** Never send `STBR`/`STSBR` baud-change commands to a Bluetooth OBDLink MX+ (those are for USB adapters only and can break the internal BT link until power-cycled).

#### Copy-Paste Safe Listen-Only Setup (`7-ID Lean + ECU`, ~534 fps, zero overflows)
```text
ATZ                 # Reset adapter
ATE0                # Echo OFF
ATL0                # Linefeeds OFF
ATS0                # Spaces OFF (saves 8 bytes/frame!)
ATH1                # Headers ON (includes 3-char 11-bit CAN ID)
ATCAF0              # CAN Auto Formatting OFF (listen-only safety)
ATCFC0              # CAN Flow Control ACKs OFF (zero-transmit safety)
ATSP6               # ISO 15765-4 CAN, 11-bit, 500 kbps
STFCP               # Clear existing pass filters
STFAP 274,7FF       # 200 Hz: OEM Continental Lean Angle
STFAP 210,7FF       # 100 Hz: Front & Rear Analog Brake Pressure
STFAP 530,7FF       # 100 Hz: RPM, Vehicle Speed, Rider Grip (APS)
STFAP 570,7FF       # 100 Hz: Actual Throttle Blade (TPS), Brake/Clutch Switches
STFAP 540,7FF       #  10 Hz: Gear + Kickstand Switch
STFAP 550,7FF       #  10 Hz: TC Active + Ride Mode + Battery + Fuel
STFAP 58A,7FF       #  14 Hz: Front & Rear ABS Active
STM                 # Start hardware-filtered passive monitor
```

* **Alternative Wheelie / Slip Profile (~434 fps):** Swap `STFAP 274,7FF` for `STFAP 208,7FF` (Front & Rear wheel speeds) if you want separate front/rear wheel slip & wheelie detection over Bluetooth Classic with extra headroom.
* **Want ALL 17 IDs at full 100–200 Hz simultaneously?** Use a wired USB-CAN adapter (e.g., OBDLink EX / CANable / SocketCAN) or an under-seat **ESP32 + CAN transceiver** (`TWAI` hardware CAN controller) that ingests the full 500 kbps bus natively and packs all decoded signals into a single ~48-byte binary **BLE 5.0 2M PHY** packet at 100 Hz (`4.8 KB/s`).

---

## 5. Initialism Glossary

* **ABS** — Anti-lock Braking System
* **APS** — Accelerator Position Sensor (the rider's twist-grip demand)
* **ASCII** — American Standard Code for Information Interchange (human-readable text encoding, e.g. `"274008000..."`)
* **BLE** — Bluetooth Low Energy (`2M PHY` = 2 megabits/sec high-speed physical radio layer in Bluetooth 5.0+)
* **CAN / HS-CAN** — Controller Area Network / High-Speed CAN (`500 kbps` motorcycle powertrain/chassis bus)
* **DLC** — Data Length Code (number of payload bytes in a CAN frame, 0–8)
* **ECU** — Engine Control Unit
* **IMU** — Inertial Measurement Unit (6-axis accelerometer + gyroscope)
* **LE** — Little-Endian (least-significant byte transmitted first)
* **LSB** — Least Significant Bit (one unit of raw integer resolution)
* **OBD-II** — On-Board Diagnostics, Generation 2 (standard 16-pin connector)
* **QS** — Quickshifter (clutchless upshift/downshift assist)
* **SPP** — Serial Port Profile (Bluetooth Classic virtual serial cable mode)
* **STFAP / STM / STMA** — ScanTool (STN chip) Filter Add Pass / Monitor Filtered / Monitor All commands
* **TC** — Traction Control
* **TPS** — Throttle Position Sensor (the actual physical throttle butterfly blade driven by the ECU)
* **TWAI** — Two-Wire Automotive Interface (Espressif's name for the built-in CAN controller on ESP32 chips)
* **UART** — Universal Asynchronous Receiver-Transmitter (chip-to-chip serial link)
* **WOT** — Wide-Open Throttle (100% twist-grip)
