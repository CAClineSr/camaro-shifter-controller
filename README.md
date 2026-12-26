# `camaro-shifter-controller`

Bare-metal Rust (`#![no_std]`, RTIC v2) satellite sensing ECU targeting an **STM32F103C8T6 ("Blue Pill")** that reads a **Melexis MLX90393** 3-axis Hall sensor on the Tremec TR3160 6-speed manual shifter and publishes classified gear position & raw magnetic field over **500 kbps CAN** to the primary STM32H723 ECU (`camaro-hybrid-controller`).

## Workspace Layout

```text
camaro-shifter-controller/
├── camaro-docs/                 # Shared ecosystem specs & rules (submodule)
└── crates/
    ├── shifter-core/            # Pure #![no_std], zero-HAL logic (host-testable)
    │   ├── mlx90393.rs          # MLX90393 protocol + embedded-hal 0.2 driver
    │   ├── cal.rs               # 92-byte ShifterCal image (Page 63 + CRC-32)
    │   ├── classifier.rs        # Integer 3D nearest-centroid gate classifier
    │   └── node.rs              # 0x620/0x621 frame builder (via can-defs::shifter_node) & ShifterLiveRam
    └── shifter-firmware/        # RTIC v2 STM32F103C8T6 firmware
        ├── memory.x             # 63 KiB FLASH + 1 KiB CAL_FLASH @ 0x0800FC00 + 20 KiB RAM
        ├── board.rs             # Bus-silent panic / HardFault fail-safe
        ├── ram_symbols.rs       # RustTooner DWARF symbols
        └── main.rs              # RTIC v2 tasks (TIM4 RTM, CAN RX, 100 Hz sense, Page 63 commit, WFI idle)
```

## Hardware Connections

- **MLX90393 (I²C1 @ 400 kHz, addr `0x0C`):** `PB6` = SCL, `PB7` = SDA (requires external pull-ups to 3.3 V; software-timed `RM`+`SM` pipeline, no `DRDY` pin).
- **bxCAN (CAN1 @ 500 kbps):** `PA11` = `CAN_RX`, `PA12` = `CAN_TX`.
- **Status LED:** `PC13` active-LOW (1 Hz = healthy, 5 Hz = `Fault`, solid = `panic`/`HardFault`).

For complete pin-to-pin wiring tables, breakout variants (`CJMCU-90393` / Adafruit / SparkFun & `TCAN334GDR` SOIC-8), `12 V -> 3.3 V` buck power rules, and bench bring-up checks, see [`docs/HARDWARE_WIRING.md`](docs/HARDWARE_WIRING.md).

## CAN Messages (`500 kbps`, Standard 11-bit IDs, Little-Endian)

| ID | Cadence | Message | Summary |
|---|---|---|---|
| `0x620` | `100 Hz` | `Shifter_GearStatus` | `Gear` (`0=N`, `1..6`, `7=R`, `14=Transit`, `15=Fault`), `GateLocked`, `SensorOk`, `CalFromFlash`, `CalWorkingRam`, `CandidateGear`, `NodeState`, `GateDistancePct`, `FaultFlags`, `I2cErrorCount`, `CanTxErrorCount`, `RollingCounter` (4-bit), `Checksum` (CRC-8/SAE-J1850) |
| `0x621` | `100 Hz` | `Shifter_RawField` | Normalised signed `FieldX`, `FieldY`, `FieldZ` (`i16` LSB) and raw `TempRaw` (`u16`) |
| `0x702` / `0x703` | On-demand | XCP CRO / DTO | ASAM XCP-on-CAN calibration slave (distinct from H723's `0x700`/`0x701`) |

## Gate Calibration Workflow (RustTooner / SWD)

1. Flash firmware with `preserve_cal_flash: true`. While uncalibrated (`CAL_DEFAULT`), `0x620` reports `Gear = Fault` and `0x621` + `SHIFTER_LIVE_RAM` stream live `x_lsb` / `y_lsb` / `z_lsb`.
2. Park the shifter in each gate (`N`, `1..6`, `R`) and record `SHIFTER_LIVE_RAM.{x_lsb, y_lsb, z_lsb}`.
3. Write the 8 `GateCal` centroids and `radius_lsb` values into `WORKING_CAL_RAM` via RustTooner (`push_live_ram`) or XCP (`0x702`/`0x703`). `ShifterCal::validate_bounds()` enforces non-overlapping capture spheres and `T_CONV <= 8 ms`.
4. Persist to Page 63 (`0x0800_FC00`) by writing `0x5449_4D43` (`"CMIT"`) to `CAL_COMMIT_REQUEST` and reading `CAL_COMMIT_STATUS` (`2` = `OK`). Once a Flash calibration is active, commits require the shifter to be locked in `Neutral`.

## Build & Test

```bash
cargo test --offline
cargo check-fw --offline
cargo build-fw-release --offline
```
