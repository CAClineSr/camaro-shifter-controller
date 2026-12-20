# `camaro-shifter-controller` — Repository Agent Guide

Bare-metal Rust (`#![no_std]`, RTIC v2) satellite sensing ECU on an **STM32F103C8T6 ("Blue Pill")** that polls a **Melexis MLX90393** 3D Hall sensor on the Tremec TR3160 6MT shifter and publishes classified gear & raw magnetic field over **500 kbps bxCAN** to the primary **STM32H723ZGT6** supervisory ECU (`camaro-hybrid-controller`).

---

## Shared Ecosystem Docs (`./camaro-docs`)
- **System Design & Cross-Repo Rules:** `./camaro-docs/docs/software_rules/design.md`
- **Automotive Rust & Embedded Rules:** `./camaro-docs/docs/software_rules/rust-embedded.md`
- **RTIC Timing, Priorities & Bus Rates:** `./camaro-docs/docs/software_rules/timing-and-loops.md`
- **Hardware Pinout & Electrical Safety:** `./camaro-docs/docs/hardware_desc/HARDWARE_FK723M1_ZGT6.md`
- **HIL & Vehicle Commissioning Plan:** `./camaro-docs/docs/hardware_desc/HIL_TEST_BENCH_PLAN.md`
- **Current Bench Verification Status:** `./camaro-docs/docs/hardware_desc/BENCH_HANDOFF_STATUS.md`
- **2023 Camaro 3-Bus CAN Findings:** `./camaro-docs/docs/can_bus/camaro_2023_bus_findings.md`

---

## Hardware Pinout & Memory Map (`STM32F103C8T6`)

| Subsystem | Peripheral | Pins | Configuration | Notes |
|---|---|---|---|---|
| **3D Hall Sensor** | `I2C1` | `PB6` (SCL), `PB7` (SDA) | 400 kHz Fast Mode, Open-Drain | MLX90393 @ `0x0C` (`A1=A0=0`), software-timed `RM`+`SM` pipeline (no `DRDY` pin); external pull-ups required |
| **Vehicle CAN** | `CAN1` (`bxCAN`) | `PA11` (`CAN_RX`), `PA12` (`CAN_TX`) | 500 kbps (`BTR_500K_AT_36MHZ`, 87.5% SP) | `PA11` uses internal pull-up for safe bare-bench recessive state; `USB` peripheral disabled |
| **Status LED** | `GPIOC` | `PC13` | Push-Pull (active-LOW) | 1 Hz blink = healthy, 5 Hz = `Fault` gear, solid ON = `panic` / `HardFault` |
| **Clock Tree** | `HSE` + `PLL` | `PD0`/`PD1` (8 MHz crystal) | `SYSCLK = 72 MHz`, `PCLK1 = 36 MHz` | `TIM2 -> TIM3` chained 32-bit `1 µs` counter; `TIM4` 10 Hz RTM supervisor + `IWDG` (300 ms) |

- **Linker map (`crates/shifter-firmware/memory.x`):** `FLASH` = `63 KiB @ 0x0800_0000`, `CAL_FLASH` (Page 63) = `1 KiB @ 0x0800_FC00`, `RAM` = `20 KiB @ 0x2000_0000`.
- **No FPU:** Target is `thumbv7m-none-eabi` (Cortex-M3). Keep all classification and scaling integer-only (`i16`/`i32`/`u64`).

---

## CAN IDs & Calibration Symbols

| ID | Direction | Frame / Purpose |
|---|---|---|
| `0x620` | TX @ `100 Hz` | `Shifter_GearStatus`: classified gear (`N, 1..6, R, Transit, Fault`), lock/sensor/cal flags, candidate, node state, distance %, fault flags, I²C/CAN error counts, 4-bit rolling counter, CRC-8/SAE-J1850 |
| `0x621` | TX @ `100 Hz` | `Shifter_RawField`: normalised `X`, `Y`, `Z` (`i16` LSB) and raw `TempRaw` (`u16`) |
| `0x702` / `0x703` | RX / TX | XCP-on-CAN calibration CRO / DTO (distinct from H723's `0x700`/`0x701`) |

- **RustTooner DWARF RAM symbols:**
  - `WORKING_CAL_RAM` (`ShifterCal`, 92 B) — live Working Page polled via `ecu_rtm_cm::cal_ram::poll_working_cal_ram_if_changed`
  - `RTM_LIVE_RAM` (`RtmLiveSnapshot<3>`) — CPU load, task exec/period/overruns, MSP stack watermark, reset reason
  - `SHIFTER_LIVE_RAM` (`ShifterLiveRam`) — live `x_lsb`/`y_lsb`/`z_lsb`/`temp_deci_c`, gear, fault flags, bus counters
  - `CAL_COMMIT_REQUEST` / `CAL_COMMIT_STATUS` (`AtomicU32`) — write `0x5449_4D43` (`"CMIT"`) to burn active calibration to Page 63 (`0x0800_FC00`, gated behind `Neutral` lock if Flash cal is active)

---

## Cross-OS Build & Verification Commands

- **Host unit tests (`shifter-core`):** `cargo test --offline` (or `cargo test-host --offline`)
- **Firmware type-check:** `cargo check-fw --offline`
- **Firmware build (debug / release):** `cargo build-fw --offline`, `cargo build-fw-release --offline`
- **Sync shared BSW & CAN definitions (`stm32-ecu-bsw`, `camaro-can-defs`):**
  - `cargo sync-shared` (updates only `can-defs` and `ecu-*` git SHAs in `Cargo.lock`; run `cargo test-host` and `cargo check-fw` immediately afterward to catch cross-ECU breaks early while keeping standard build aliases offline-safe)
- **Clippy:** `cargo clippy --offline --tests -- -D warnings` and `cargo clippy --offline -p shifter-firmware --target thumbv7m-none-eabi -- -D warnings`
- **Flashing & live tuning:** Use the **`RustTooner` MCP server** (`flash_firmware_elf` with `preserve_cal_flash: true`, `push_live_ram`, `watch_ram_vars`, `read_rtt_logs`).
- **Workspace hygiene:** Never commit machine-specific absolute paths; maintain LF line endings (`.gitattributes`); keep `shifter-core` `#![forbid(unsafe_code)]` with zero HAL dependencies.
