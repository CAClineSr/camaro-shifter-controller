# Camaro Shifter Controller — Hardware Wiring Guide

Complete bench and in-vehicle pin-to-pin wiring reference for the **`camaro-shifter-controller`** satellite sensing node (`shifter-firmware`).

---

## 1. Module Summary (4-Board System)

All three logic ICs operate natively on a single shared **`+3.30 V`** rail (`3.20–3.40 V`), eliminating 5 V level shifters.

| Module | Part / Board | Role in `shifter-firmware` | Key Interface & Power |
|---|---|---|---|
| **Power Supply** | `12 V → 3.3 V` Buck Converter | Steps vehicle switched `12 V IGN` (or bench `12 V` PSU) down to a single regulated `+3.30 V` rail | `IN+`/`IN-` = `12 V` (`9–16 V`), `OUT+`/`OUT-` = `+3.30 V` |
| **MCU** | STM32F103C8T6 ("Blue Pill") | Runs `shifter-firmware` (`72 MHz SYSCLK`, `36 MHz PCLK1`, RTIC v2 100 Hz loop, `PC13` active-LOW status LED) | Powered via `3.3` pin (`2.0–3.6 V`); `I2C1` (`PB6`/`PB7`), `CAN1` (`PA11`/`PA12`) |
| **3D Hall Sensor** | Melexis `MLX90393` Breakout | Measures shifter magnet `X`/`Y`/`Z` + die temp at `100 Hz` via software-timed `RM`+`SM` pipeline (no `INT`/`DRDY` or `TRIG` pin used) | `I2C1` @ `400 kHz`, 7-bit address `0x0C` (`A1=0, A0=0`), `2.2–3.6 V` |
| **CAN Transceiver** | TI `TCAN334` (`TCAN334GDR`) Breakout | Native `3.3 V` CAN / CAN-FD transceiver (SOIC-8) publishing `0x620` (`Shifter_GearStatus`), `0x621` (`Shifter_RawField`), and `0x702`/`0x703` (XCP) | `500 kbps` (`BTR_500K_AT_36MHZ`, 87.5% SP), `3.0–3.6 V` |

---

## 2. System Wiring Diagram

```text
  [12 V IGN / Bench PSU]
     │  (In-car: 1–2 A fuse -> SS14 Schottky -> SMBJ18A TVS -> 22–47 µF + 100 nF)
     ▼
  ┌─────────────────────────┐
  │  12V → 3.3V Buck Conv.  │
  │  IN+   IN-   OUT+  OUT- │
  └───────────────┬─────┬───┘
                  │     └──────────────────────────────────────────────────┐
         +3.30 V  │                                                        │ GND
                  ├──────────────────────┬───────────────────────┐         │
                  │                      │                       │         │
                  ▼                      ▼                       ▼         ▼
        ┌───────────────────┐  ┌───────────────────┐  ┌─────────────────────┐
        │   Blue Pill       │  │ MLX90393 Breakout │  │  TCAN334 (SOIC-8)   │
        │  (STM32F103C8T6)  │  │  (Addr 0x0C)      │  │                     │
        │                   │  │                   │  │ 3: VCC  ◄── +3.3V   │
        │  3.3 ◄── +3.3V    │  │ VDD / VDD_IO ◄────┼──┤    ├── 100 nF ──┐   │
        │  G   ◄── GND      │  │ GND, A0, A1  ◄────┼──┤ 2: GND  ◄── GND ┴─┐ │
        │                   │  │ CS  ◄── +3.3V     │  │ 5: SHDN ◄── GND   │ │
        │                   │  │                   │  │ 8: STB  ◄── GND   │ │
        │  B6 (SCL) ────────┼──┼─► SCL  (4.7k PU)  │  │                   │ │
        │  B7 (SDA) ────────┼──┼─► SDA  (4.7k PU)  │  │                   │ │
        │                   │  │ INT/TRIG/MS = NC  │  │                   │ │
        │                   │  │                   │  │                   │ │
        │  A12 (CAN1_TX) ───┼──┼───────────────────┼──┼─► 1: TXD          │ │
        │  A11 (CAN1_RX) ◄──┼──┼───────────────────┼──┼── 4: RXD          │ │
        │                   │  └───────────────────┘  │                   │ │
        │  BOOT0 = 0 (GND)  │                         │ 7: CANH ──┬───────┼─┼─► CAN_H
        │  BOOT1 = 0 (GND)  │                         │           │[120Ω*]│ │
        │  USB: DO NOT PLUG │                         │ 6: CANL ──┴───────┼─┼─► CAN_L
        └───────────────────┘                         └───────────────────┴─┘
          *120 Ω across CANH/CANL ONLY at bench bus ends; OMIT when tapping vehicle bus.
```

```mermaid
flowchart LR
    PSU["12V IGN / Bench PSU"] -->|"+12V & GND"| BUCK["12V to 3.3V Buck Converter"]
    BUCK -->|"+3.30V Rail"| BP["Blue Pill STM32F103C8T6 (pin 3.3)"]
    BUCK -->|"+3.30V Rail"| MLX["MLX90393 Breakout (VDD/VDD_IO)"]
    BUCK -->|"+3.30V Rail"| TCAN["TCAN334 Breakout (Pin 3 VCC)"]
    BUCK -->|"Shared GND"| BP
    BUCK -->|"Shared GND"| MLX
    BUCK -->|"Shared GND"| TCAN
    BP <-->|"PB6 SCL / PB7 SDA (400 kHz I2C1 + pull-ups)"| MLX
    BP -->|"PA12 CAN1_TX -> Pin 1 TXD"| TCAN
    TCAN -->|"Pin 4 RXD -> PA11 CAN1_RX"| BP
    TCAN <-->|"Pin 7 CANH / Pin 6 CANL (500 kbps)"| BUS["Vehicle or Bench CAN Bus"]
```

---

## 3. Master Net-by-Net Pin Connection Matrix

| Net / Signal | 12V→3.3V Buck | Blue Pill (Silkscreen / MCU Pin) | MLX90393 Breakout | TCAN334 Breakout (SOIC-8 Pin #) | Passives & Wiring Notes |
|---|---|---|---|---|---|
| **`+12V_IN`** | `IN+` (`VIN+`) | — *(Do NOT connect)* | — *(Do NOT connect)* | — *(Do NOT connect)* | Bench `12 V` PSU `+` or Vehicle Switched `12 V IGN`. In-car: `1–2 A` fuse → Schottky reverse-polarity diode → `SMBJ18A`/`SMBJ24A` TVS → bulk cap. |
| **`+3.3V`** | `OUT+` (`VOUT+`) | **`3.3`** *(bottom corners — **NOT `VB` and NOT `5V`**)* | `VDD` + `VDD_IO` *(CJMCU)* / `VIN` *(Adafruit)* / `3.3V` *(SparkFun)* | **Pin 3 (`VCC`)** | Trim & verify `3.30 V` (`3.20–3.40 V`) **before** connecting boards! Place `100 nF` ceramic cap across TCAN334 Pin 3 (`VCC`) and Pin 2 (`GND`). |
| **`GND`** | `IN-` / `OUT-` | **`G`** | `GND` *(+ `A0`, `A1` if unstrapped)* | **Pin 2 (`GND`)**, **Pin 5 (`SHDN`)**, **Pin 8 (`STB`)** | Common ground across all 4 boards, SWD probe `GND`, and CAN bus `GND` reference. |
| **`I2C1_SCL`** | — | **`B6`** (`PB6`, `Alternate<OpenDrain>`) | **`SCL`** | — | `400 kHz` Fast Mode. Requires `2.2 kΩ – 4.7 kΩ` pull-up to `+3.3V` (check if breakout includes onboard pull-ups). |
| **`I2C1_SDA`** | — | **`B7`** (`PB7`, `Alternate<OpenDrain>`) | **`SDA`** | — | `400 kHz` Fast Mode. Requires `2.2 kΩ – 4.7 kΩ` pull-up to `+3.3V`. Keep sensor leads `< 25–30 cm`. |
| **`MLX_CS`** | — | — | **`CS`** | — | Tie **HIGH to `+3.3V`** (direct or via `10 kΩ`) on `CJMCU-90393` if not pulled up onboard; selects I²C mode (`CS=1`). Pre-pulled HIGH on Adafruit/SparkFun. |
| **`MLX_ADDR`** | — | — | **`A0`**, **`A1`** | — | Tie **LOW to `GND`** (`A1=0, A0=0` → 7-bit address `0x0C`, matching `MLX90393_DEFAULT_ADDR`). Pre-strapped LOW on most breakouts; verify with DMM. |
| **`MLX_UNUSED`** | — | — | **`INT` (`DRDY`)**, **`TRIG`**, **`MS` (`MISO`)** | — | **Leave unconnected (`NC`)**. Do NOT ground `INT` or `MS` (they are outputs). Firmware uses a 10 ms software-timed `RM`+`SM` pipeline with `EXT_TRG` disabled. |
| **`CAN1_TX`** | — | **`A12`** (`PA12`, `Alternate<PushPull>`) | — | **Pin 1 (`TXD` / `CTX`)** | **Straight-through** (`TX → TXD`; do NOT swap!). Keep Blue Pill onboard `R10` pull-up on `PA12` so `TXD` stays recessive during reset. |
| **`CAN1_RX`** | — | **`A11`** (`PA11`, `Input<PullUp>`) | — | **Pin 4 (`RXD` / `CRX`)** | **Straight-through** (`RXD → RX`). Firmware enables `PA11` internal pull-up so bare-bench tests without a transceiver stay recessive. |
| **`TCAN_MODE`** | — | — | — | **Pin 5 (`SHDN`)**, **Pin 8 (`STB`)** | Tie both **LOW to `GND`** (direct or via `10 kΩ` pull-downs) for continuous Normal High-Speed mode. Do not leave floating in noisy vehicle harnesses. |
| **`CAN_H` / `CAN_L`** | — | — | — | **Pin 7 (`CANH`)**, **Pin 6 (`CANL`)** | Twisted pair (`~30–40` twists/m). Install `120 Ω` across `CANH`/`CANL` **only** at bench bus ends; **omit** when tapping an existing vehicle CAN trunk. |
| **`STATUS_LED`** | — | **`C13`** (`PC13`, onboard LED) | — | — | Active-LOW onboard LED: `1 Hz` = healthy & calibrated, `5 Hz` = `Fault` (incl. uncalibrated `CAL_DEFAULT`), solid ON = `panic` / `HardFault` (bus-silent). |
| **`SWD_DEBUG`** | — | **`DIO`** (`PA13`), **`CLK`** (`PA14`), **`G`** *(+ optional `R` / `NRST`)* | — | — | ST-Link / CMSIS-DAP probe for flashing & `RustTooner`. **Leave probe `3.3V` disconnected** whenever the 12V→3.3V buck is powered! |

---

## 4. Detailed Per-Chip Notes, Breakout Variants & Hardware Traps

### 4.1 `12 V → 3.3 V` Buck Converter
1. **Mandatory Pre-Flight Voltage Trim:**
   - If using an adjustable buck module (e.g., MP1584, Mini360, LM2596), power it from `12 V` **with nothing else connected** and adjust the trimpot with a multimeter until `OUT+` reads **`3.30 V`** (`3.20–3.40 V` acceptable; `MLX90393` and `STM32F103` absolute maximum is `3.6 V`).
   - Lock the trimpot with a small drop of hot glue or nail polish once set so vehicle vibration cannot drift the output rail.
2. **In-Vehicle Automotive Protection (12 V IGN Input):**
   - Vehicle `12 V IGN` sees cranking dips (`~8–9 V`), alternator ripple, and load-dump transients (`> 30 V`).
   - Recommended input stage before the buck `IN+`:
     `12 V IGN` → **`1–2 A` inline fuse** → **series Schottky diode** (`SS14` / `1N5819`, reverse-polarity protection) → **`SMBJ18A` (or `SMBJ24A`) TVS diode to `GND`** → **`22–47 µF` (`≥ 35 V`) electrolytic + `100 nF` ceramic** input bypass.

### 4.2 Blue Pill (`STM32F103C8T6`) Hardware Traps
1. **`3.3` vs. `VB` Pin Trap:**
   - The top-left corner pin next to `C13` is **`VB` (`VBAT`)** — that is the RTC backup battery pin, **not** main `VDD`!
   - Connect `+3.30 V` from the buck converter to one of the **`3.3`** header pins (bottom corners of the long pin headers).
   - Never feed `+3.30 V` into the Blue Pill **`5V`** pin (the onboard LDO will drop out and starve the MCU at `~2.3 V`).
2. **`BOOT0` & `BOOT1` Jumpers:**
   - Set **both** `BOOT0` and `BOOT1` jumpers to **`0` (`GND`)** so the MCU boots directly from internal Flash (`0x0800_0000`).
3. **NEVER Plug In the Blue Pill Micro-USB Port:**
   - **CAN Signal Collision:** On the Blue Pill PCB, `PA11` (`CAN1_RX`) and `PA12` (`CAN1_TX`) are hardwired to Micro-USB `D-` and `D+` through `22 Ω` series resistors. A USB wall charger or power bank (DCP) shorts `D+` to `D-` internally, which **shorts `CAN1_TX` directly to `CAN1_RX`**. Even a PC USB port applies `15 kΩ` pull-downs on `PA11`/`PA12`.
   - **3.3 V Regulator Fight:** USB `5 V` powers the Blue Pill's onboard 3.3 V LDO (`U1`), which will fight your external `12V → 3.3V` buck converter.
   - *(Optional permanent vehicle build mod: desolder the onboard 3.3 V LDO `U1` on the Blue Pill PCB so the external buck cannot back-leak into the unpowered 5 V rail.)*
   - **Leave `R10` Alone:** The Blue Pill's onboard `R10` pull-up (`1.5 kΩ` or `10 kΩ` from `PA12` to `3.3 V`) does **not** need to be removed. It safely biases `TCAN334` `TXD` **recessive** while the MCU is in reset, and `PA12` easily sinks `< 2.2 mA` during dominant CAN bits.
4. **SWD Flashing Power Rule:**
   - Never connect an ST-Link / CMSIS-DAP probe's **`3.3V`** pin while the `12 V → 3.3 V` buck is powered (two independent 3.3 V regulators fighting can damage either regulator).
   - Connect only **`GND`**, **`SWDIO` (`DIO`)**, and **`SWCLK` (`CLK`)** (+ optional **`NRST` (`R`)**) when external buck power is active.

### 4.3 `MLX90393` Breakout Variants
Verify your exact breakout silkscreen before wiring:

| Breakout | Power Pin(s) | I²C Mode (`CS`) | Addr `0x0C` (`A0`/`A1`) | Onboard I²C Pull-Ups (`SCL`/`SDA`) |
|---|---|---|---|---|
| **`CJMCU-90393`** *(purple/blue generic)* | Wire **both `VDD` and `VDD_IO`** to `+3.3 V` | Tie **`CS` → `+3.3 V`** (direct or `10 kΩ`) if not pulled up onboard | Tie `A0` & `A1` to `GND` (verify if pre-strapped) | Check with DMM (`SCL ↔ VDD`); add external `4.7 kΩ` to `+3.3 V` if open |
| **Adafruit `#4022`** | Wire **`VIN`** → `+3.3 V` *(leave `3Vo` NC)* | Pre-pulled HIGH onboard (`CS` NC) | Pre-strapped `0x0C` onboard | Onboard `10 kΩ` pull-ups (can parallel `4.7 kΩ` if cable > 15 cm) |
| **SparkFun `SEN-14571`** *(Qwiic)* | Wire **`3.3V`** → `+3.3 V` | Pre-pulled HIGH onboard | Pre-strapped `0x0C` onboard | Onboard `2.2 kΩ` pull-ups (do **not** add extra pull-ups) |

- **400 kHz I²C Pull-Ups & Harness Routing:**
  - `PB6` and `PB7` are configured as `Alternate<OpenDrain>` with no internal pull-up. Target a net pull-up resistance of **`2.2 kΩ – 4.7 kΩ`** from `SCL` to `+3.3 V` and `SDA` to `+3.3 V`.
  - Keep the shifter-to-Blue-Pill I²C harness **`< 25–30 cm`**. **Never twist `SCL` and `SDA` together** (crosstalk corrupts edges at 400 kHz); run a flat 4-wire ribbon ordered `SCL | GND | SDA | +3.3V` or pair `SCL` with `GND` and `SDA` with `+3.3 V`.
- **Unused Pins:** Leave **`INT` (`DRDY`)**, **`TRIG`**, and **`MS` (`MISO`)** disconnected (`NC`).

### 4.4 TI `TCAN334` (`TCAN334GDR`) SOIC-8 Breakout & Termination

```text
   SOIC-8 Top View (notch / dot at Pin 1)
             ┌───v───┐
   TXD  (1) ─┤       ├─ (8) STB   ──► GND (Normal mode)
   GND  (2) ─┤       ├─ (7) CANH  ──► Bus CAN_H
   VCC  (3) ─┤       ├─ (6) CANL  ──► Bus CAN_L
   RXD  (4) ─┤       ├─ (5) SHDN  ──► GND (Active)
             └───────┘
```

- **Local Decoupling (Critical on Bare SOIC-8 Adapters):**
  - If your `TCAN334GDR` is mounted on a bare SOIC-8-to-DIP adapter PCB without onboard passives, solder a **`100 nF` (`0.1 µF`) ceramic capacitor** directly across **Pin 3 (`VCC`)** and **Pin 2 (`GND`)** (plus `4.7–10 µF` nearby) to absorb `~50–70 mA` dominant-bit current spikes.
- **`120 Ω` Termination Rules:**
  - **Bench Rig** (connected to `FK723M1-ZGT6` or a `CANable 2.0` — note that Jhoinrch CANable 2.0 screw terminals are **`CAN H | GND | CAN L`** with `GND` in the middle): install a **`120 Ω`** resistor across `CANH` and `CANL` if this node sits at a physical end of the bench bus (`~60 Ω` total across the bus with both end terminators installed).
  - **In-Vehicle Bus Tap** (tapping an existing 500 kbps Camaro CAN trunk): **omit/remove the `120 Ω` resistor** and keep the twisted-pair drop stub **`< 0.3 m`**.

---

## 5. Pre-Power Multimeter & First-Boot Verification

### Unpowered Continuity & Resistance Checks (Power OFF)
1. **`+3.3V ↔ GND`:** Must **not** be shorted (expect `> 1 kΩ` / diode drop, not `0 Ω`).
2. **`SCL ↔ +3.3V` and `SDA ↔ +3.3V`:** Measure **`2.2 kΩ – 4.7 kΩ`** (or `~10 kΩ` on stock Adafruit). If open/megaohms, add external `4.7 kΩ` pull-ups.
3. **`SHDN ↔ GND` and `STB ↔ GND`:** Measure `0 Ω` (direct tie) or `10 kΩ` (pull-down).
4. **`CANH ↔ CANL`:** Measure **`~60 Ω`** on a double-terminated bench bus (`~120 Ω` if only one end is terminated yet).

### Powered Checks (12 V Applied, Micro-USB Unplugged)
1. **Rail Voltage:** Measure `+3.30 V ± 0.10 V` at the Blue Pill `3.3` pin, MLX90393 `VDD`, and TCAN334 `VCC`.
2. **Status LED (`PC13`):**
   - **5 Hz blink:** Firmware running and publishing, currently in `Fault` gear (expected before gate calibration on `CAL_DEFAULT`, or if `MLX90393` I²C comms fail).
   - **1 Hz blink:** Healthy, `MLX90393` streaming valid samples, and valid gate calibration active.
   - **Solid ON:** `panic` or `HardFault` (CAN1 forced bus-silent).
3. **CAN & `RustTooner` Telemetry:**
   - Observe **`0x620`** (`Shifter_GearStatus`) and **`0x621`** (`Shifter_RawField`) at **`100 Hz`** on `500 kbps` CAN.
   - Inspect `SHIFTER_LIVE_RAM` in `RustTooner` (`watch_ram_vars`) to confirm `samples_ok` increments at 100 Hz, `i2c_errors == 0`, and `x_lsb` / `y_lsb` / `z_lsb` respond smoothly as you move the shifter magnet.
