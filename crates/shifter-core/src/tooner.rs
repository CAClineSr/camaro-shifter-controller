//! Compile-time `RustTooner` ECU manifest & shared RTM task specification.
//!
//! `TOONER_ECU_SPEC` is the single source of truth for both `ecu-tooner-gen` (in
//! `shifter-firmware/build.rs`, emitting `rust_tooner.json` + `.rust_tooner (INFO)` ELF
//! section) and the firmware's `RTM_SPECS` / task indices.

use core::mem::{offset_of, size_of};

use ecu_core::rtm::RtmTaskSpec;
use ecu_core::tooner::{
    CalEnumVariantSpec, CalFieldSpec, CalScalarKind, ToonerCalSpec, ToonerEcuSpec, ToonerVizSpec,
    ToonerWatchSpec, XcpCanSpec, TOONER_BSP_F103C8,
};

use crate::cal::{
    GateCal, ShifterCal, MAX_RADIUS_LSB, SHIFTER_CAL_MAGIC, SHIFTER_CAL_SCHEMA_VERSION,
    SHIFTER_CAL_SIZE,
};
use crate::shifter_node::{ID_SHIFTER_XCP_CRO, ID_SHIFTER_XCP_DTO};

/// Number of RTM-instrumented tasks (`sense_100hz`, `can_rx`, `cal_commit`).
pub const RTM_TASKS: usize = 3;
/// RTM task index for the 100 Hz sensing/classification/publish loop.
pub const TASK_SENSE: usize = 0;
/// RTM task index for the CAN RX XCP interrupt handler.
pub const TASK_CAN_RX: usize = 1;
/// RTM task index for the standstill Page 63 Flash commit task.
pub const TASK_CAL_COMMIT: usize = 2;

/// RTM task specifications shared between `shifter-firmware` and `RustTooner`.
pub const RTM_SPECS: [RtmTaskSpec; RTM_TASKS] = [
    RtmTaskSpec {
        name: "sense_100hz",
        budget_us: 2_000,
        expected_100ms_bounds: Some((8, 12)),
        fault_debounce_windows: 2,
        hard_stall_windows: 3,
    },
    RtmTaskSpec::unsupervised("can_rx", 300),
    RtmTaskSpec::unsupervised("cal_commit", 80_000),
];

const HALLCONF_VARIANTS: [CalEnumVariantSpec; 2] = [
    CalEnumVariantSpec { value: 0, name: "0x00 (2-phase)" },
    CalEnumVariantSpec { value: 12, name: "0x0C (Default 4-phase)" },
];

const fn gate_off(idx: usize, field_off: usize) -> usize {
    offset_of!(ShifterCal, gates) + idx * size_of::<GateCal>() + field_off
}

const fn gate_x(idx: usize) -> usize {
    gate_off(idx, offset_of!(GateCal, x_lsb))
}

const fn gate_y(idx: usize) -> usize {
    gate_off(idx, offset_of!(GateCal, y_lsb))
}

const fn gate_z(idx: usize) -> usize {
    gate_off(idx, offset_of!(GateCal, z_lsb))
}

const fn gate_r(idx: usize) -> usize {
    gate_off(idx, offset_of!(GateCal, radius_lsb))
}

macro_rules! gate_fields {
    ($idx:expr, $suffix:expr, $group:expr) => {
        [
            CalFieldSpec::new(
                concat!("gate_", $suffix, "_x_lsb"),
                "X Centroid",
                $group,
                "LSB",
                gate_x($idx),
                CalScalarKind::I16,
                -32768.0,
                32767.0,
            )
            .with_step(10.0, 0),
            CalFieldSpec::new(
                concat!("gate_", $suffix, "_y_lsb"),
                "Y Centroid",
                $group,
                "LSB",
                gate_y($idx),
                CalScalarKind::I16,
                -32768.0,
                32767.0,
            )
            .with_step(10.0, 0),
            CalFieldSpec::new(
                concat!("gate_", $suffix, "_z_lsb"),
                "Z Centroid",
                $group,
                "LSB",
                gate_z($idx),
                CalScalarKind::I16,
                -32768.0,
                32767.0,
            )
            .with_step(10.0, 0),
            CalFieldSpec::new(
                concat!("gate_", $suffix, "_radius_lsb"),
                "Capture Radius",
                $group,
                "LSB",
                gate_r($idx),
                CalScalarKind::U16,
                0.0,
                MAX_RADIUS_LSB as f64,
            )
            .with_step(10.0, 0)
            .with_quick_poke(true),
        ]
    };
}

const G0: [CalFieldSpec; 4] = gate_fields!(0, "n", "Gate 0 — Neutral");
const G1: [CalFieldSpec; 4] = gate_fields!(1, "1", "Gate 1 — 1st Gear");
const G2: [CalFieldSpec; 4] = gate_fields!(2, "2", "Gate 2 — 2nd Gear");
const G3: [CalFieldSpec; 4] = gate_fields!(3, "3", "Gate 3 — 3rd Gear");
const G4: [CalFieldSpec; 4] = gate_fields!(4, "4", "Gate 4 — 4th Gear");
const G5: [CalFieldSpec; 4] = gate_fields!(5, "5", "Gate 5 — 5th Gear");
const G6: [CalFieldSpec; 4] = gate_fields!(6, "6", "Gate 6 — 6th Gear");
const G7: [CalFieldSpec; 4] = gate_fields!(7, "r", "Gate 7 — Reverse");

const CAL_FIELDS: [CalFieldSpec; 43] = [
    // --- MLX90393 Sensor ---
    CalFieldSpec::new(
        "gain_sel",
        "Analog Gain (GAIN_SEL)",
        "MLX90393 Sensor",
        "",
        offset_of!(ShifterCal, gain_sel),
        CalScalarKind::U8,
        0.0,
        7.0,
    ),
    CalFieldSpec::new(
        "resolution",
        "Axis Resolution (RES)",
        "MLX90393 Sensor",
        "",
        offset_of!(ShifterCal, resolution),
        CalScalarKind::U8,
        0.0,
        3.0,
    ),
    CalFieldSpec::new(
        "osr",
        "Magnetic Oversampling (OSR)",
        "MLX90393 Sensor",
        "",
        offset_of!(ShifterCal, osr),
        CalScalarKind::U8,
        0.0,
        3.0,
    ),
    CalFieldSpec::new(
        "dig_filt",
        "Digital Filter (DIG_FILT)",
        "MLX90393 Sensor",
        "",
        offset_of!(ShifterCal, dig_filt),
        CalScalarKind::U8,
        0.0,
        7.0,
    ),
    CalFieldSpec::new(
        "hallconf",
        "Hall Spinning Config (HALLCONF)",
        "MLX90393 Sensor",
        "",
        offset_of!(ShifterCal, hallconf),
        CalScalarKind::U8,
        0.0,
        12.0,
    )
    .with_enums(&HALLCONF_VARIANTS),
    CalFieldSpec::new(
        "osr2",
        "Temp Oversampling (OSR2)",
        "MLX90393 Sensor",
        "",
        offset_of!(ShifterCal, osr2),
        CalScalarKind::U8,
        0.0,
        3.0,
    ),
    // --- Classifier & Plausibility ---
    CalFieldSpec::new(
        "debounce_samples",
        "Gate Lock Debounce",
        "Classifier & Plausibility",
        "ticks",
        offset_of!(ShifterCal, debounce_samples),
        CalScalarKind::U8,
        1.0,
        50.0,
    )
    .with_quick_poke(true),
    CalFieldSpec::new(
        "stale_limit_samples",
        "Fault Hold Stale Limit",
        "Classifier & Plausibility",
        "ticks",
        offset_of!(ShifterCal, stale_limit_samples),
        CalScalarKind::U8,
        1.0,
        100.0,
    )
    .with_quick_poke(true),
    CalFieldSpec::new(
        "hysteresis_lsb",
        "Gate Unlock Hysteresis",
        "Classifier & Plausibility",
        "LSB",
        offset_of!(ShifterCal, hysteresis_lsb),
        CalScalarKind::U16,
        0.0,
        MAX_RADIUS_LSB as f64,
    )
    .with_step(10.0, 0)
    .with_quick_poke(true),
    CalFieldSpec::new(
        "field_mag_min_lsb",
        "Plausible Field Min",
        "Classifier & Plausibility",
        "LSB",
        offset_of!(ShifterCal, field_mag_min_lsb),
        CalScalarKind::U16,
        1.0,
        65534.0,
    )
    .with_step(10.0, 0),
    CalFieldSpec::new(
        "field_mag_max_lsb",
        "Plausible Field Max",
        "Classifier & Plausibility",
        "LSB",
        offset_of!(ShifterCal, field_mag_max_lsb),
        CalScalarKind::U16,
        2.0,
        65535.0,
    )
    .with_step(50.0, 0),
    // --- 8 Gate Calibration Spheres (N, 1..6, R) ---
    G0[0], G0[1], G0[2], G0[3],
    G1[0], G1[1], G1[2], G1[3],
    G2[0], G2[1], G2[2], G2[3],
    G3[0], G3[1], G3[2], G3[3],
    G4[0], G4[1], G4[2], G4[3],
    G5[0], G5[1], G5[2], G5[3],
    G6[0], G6[1], G6[2], G6[3],
    G7[0], G7[1], G7[2], G7[3],
];

const DEFAULT_WATCHES: [ToonerWatchSpec; 10] = [
    ToonerWatchSpec::new("SHIFTER_LIVE_RAM.x_lsb", true),
    ToonerWatchSpec::new("SHIFTER_LIVE_RAM.y_lsb", true),
    ToonerWatchSpec::new("SHIFTER_LIVE_RAM.z_lsb", true),
    ToonerWatchSpec::new("SHIFTER_LIVE_RAM.gear", true),
    ToonerWatchSpec::new("SHIFTER_LIVE_RAM.gate_distance_pct", false),
    ToonerWatchSpec::new("SHIFTER_LIVE_RAM.temp_deci_c", false),
    ToonerWatchSpec::new("SHIFTER_LIVE_RAM.fault_flags", false),
    ToonerWatchSpec::new("SHIFTER_LIVE_RAM.samples_ok", false),
    ToonerWatchSpec::new("SHIFTER_LIVE_RAM.i2c_errors", false),
    ToonerWatchSpec::new("RTM_LIVE_RAM.cpu_load_pct_x10", true),
];

const ELF_CANDIDATES: [&str; 4] = [
    "target/thumbv7m-none-eabi/release/shifter-firmware",
    "target/thumbv7m-none-eabi/debug/shifter-firmware",
    "../../target/thumbv7m-none-eabi/release/shifter-firmware",
    "../../target/thumbv7m-none-eabi/debug/shifter-firmware",
];

/// Complete `RustTooner` ECU descriptor for `camaro-shifter-controller` (`STM32F103C8T6`).
pub const TOONER_ECU_SPEC: ToonerEcuSpec = ToonerEcuSpec {
    ecu_id: "camaro-shifter-f103",
    ecu_name: "Camaro TR3160 Shifter Sensor",
    description: "STM32F103C8T6 Blue Pill + MLX90393 3D Hall shifter gear classifier (500 kbps bxCAN 0x620/0x621, XCP 0x702/0x703)",
    binary_name: "shifter-firmware",
    elf_candidates: &ELF_CANDIDATES,
    preserve_cal_on_flash: true,
    rtt_enabled: true,
    rtt_channel: 0,
    bsp: TOONER_BSP_F103C8,
    rtm_symbol: Some("RTM_LIVE_RAM"),
    rtm_tasks: &RTM_SPECS,
    calibration: Some(ToonerCalSpec {
        working_ram_symbol: "WORKING_CAL_RAM",
        flash_symbol: "REF_CAL_FLASH_BYTES",
        magic: SHIFTER_CAL_MAGIC,
        magic_offset: offset_of!(ShifterCal, magic),
        schema_version: SHIFTER_CAL_SCHEMA_VERSION,
        schema_version_offset: offset_of!(ShifterCal, schema_version),
        block_size: SHIFTER_CAL_SIZE,
        block_size_offset: offset_of!(ShifterCal, block_size),
        trailing_crc32: true,
        default_bytes: &ShifterCal::DEFAULT_WITH_CRC_BYTES,
        cfg_dir: "calibrations",
        default_cfg: None,
        xcp: Some(XcpCanSpec {
            rx_can_id: ID_SHIFTER_XCP_CRO,
            tx_can_id: ID_SHIFTER_XCP_DTO,
            baudrate: 500_000,
        }),
        fields: &CAL_FIELDS,
        tables_2d: &[],
        curves_1d: &[],
        transfer_windows: &[],
    }),
    visualization: ToonerVizSpec::default_for(&DEFAULT_WATCHES),
};

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::indexing_slicing, clippy::panic)]
mod tests {
    extern crate std;
    use std::collections::BTreeSet;

    use super::*;

    #[test]
    fn tooner_ecu_spec_validates_and_serializes() {
        ecu_tooner_gen::validate_ecu_spec(&TOONER_ECU_SPEC).unwrap();
        let json = ecu_tooner_gen::to_manifest_json(&TOONER_ECU_SPEC).unwrap();
        assert!(json.contains("\"chip\": \"STM32F103C8Tx\""));
        assert!(json.contains("\"flash_addr\": \"0x0800FC00\""));
        assert!(json.contains("\"working_ram_symbol\": \"WORKING_CAL_RAM\""));
    }

    #[test]
    fn cal_fields_have_unique_keys_and_non_overlapping_ranges() {
        let cal = TOONER_ECU_SPEC.calibration.as_ref().unwrap();
        let mut keys = BTreeSet::new();
        let mut occupied = [false; SHIFTER_CAL_SIZE];
        for f in cal.fields {
            assert!(keys.insert(f.key), "duplicate field key: {}", f.key);
            let end = f.offset + f.scalar.byte_size();
            assert!(end <= SHIFTER_CAL_SIZE - 4, "field {} overlaps CRC", f.key);
            for slot in &mut occupied[f.offset..end] {
                assert!(!*slot, "overlapping byte offset for field {}", f.key);
                *slot = true;
            }
        }
        assert_eq!(keys.len(), 43);
    }
}
