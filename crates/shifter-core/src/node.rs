//! Assembles the `0x620` / `0x621` CAN payloads (via the shared `can-defs` codecs) and the
//! `SHIFTER_LIVE_RAM` debug snapshot from one classifier decision + node health.

use crate::shifter_node::{
    fault_flags, ShifterGear, ShifterGearStatus, ShifterNodeState, ShifterRawField,
};

use crate::classifier::GearDecision;
use crate::mlx90393::MlxSample;

/// Node-level health inputs OR-ed into the status frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NodeHealth {
    /// Saturating total I²C / sensor errors since boot.
    pub i2c_errors: u32,
    /// bxCAN `ESR.TEC`.
    pub can_tec: u8,
    pub can_error_passive: bool,
    /// RTM supervisor timing fault — forces gear `Fault` (data may be late).
    pub rtm_timing_fault: bool,
    pub cal_from_flash: bool,
    pub cal_working_ram: bool,
    pub cal_commit_active: bool,
}

/// Derives the node lifecycle state for a published decision.
pub fn node_state(gear: ShifterGear, flags: u8, commit_active: bool) -> ShifterNodeState {
    if commit_active {
        ShifterNodeState::CalCommit
    } else if gear == ShifterGear::Fault {
        ShifterNodeState::Fault
    } else if flags != 0 {
        ShifterNodeState::Degraded
    } else {
        ShifterNodeState::Running
    }
}

/// Rolling-counter owner and frame builder.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FramePublisher {
    counter: u8,
}

impl FramePublisher {
    pub const fn new() -> Self {
        Self { counter: 0 }
    }

    /// Builds the `0x620` status struct and advances the 4-bit rolling counter.
    pub fn gear_status(&mut self, d: &GearDecision, h: &NodeHealth) -> ShifterGearStatus {
        let mut flags = d.fault_flags;
        if h.can_error_passive {
            flags |= fault_flags::CAN_ERROR_PASSIVE;
        }
        if h.rtm_timing_fault {
            flags |= fault_flags::RTM_TIMING_FAULT;
        }
        let (gear, locked) = if h.rtm_timing_fault { (ShifterGear::Fault, false) } else { (d.gear, d.gate_locked) };
        let status = ShifterGearStatus {
            gear,
            gate_locked: locked,
            sensor_ok: d.sensor_ok,
            cal_from_flash: h.cal_from_flash,
            cal_working_ram: h.cal_working_ram,
            candidate: d.candidate,
            node_state: node_state(gear, flags, h.cal_commit_active),
            gate_distance_pct: d.gate_distance_pct,
            fault_flags: flags,
            i2c_error_count: h.i2c_errors.min(u8::MAX as u32) as u8,
            can_tx_error_count: h.can_tec,
            rolling_counter: self.counter,
            checksum: 0,
        };
        self.counter = (self.counter + 1) & 0x0F;
        status
    }

    /// Builds the `0x621` raw field struct.
    pub fn raw_field(sample: &MlxSample) -> ShifterRawField {
        ShifterRawField { x_lsb: sample.x_lsb, y_lsb: sample.y_lsb, z_lsb: sample.z_lsb, temp_raw: sample.temp_raw }
    }
}

/// `SHIFTER_LIVE_RAM` — flat, DWARF-friendly snapshot for RustTooner `watch_ram_vars`
/// (gate calibration: park the lever in each gate and read `x_lsb`/`y_lsb`/`z_lsb`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ShifterLiveRam {
    pub x_lsb: i16,
    pub y_lsb: i16,
    pub z_lsb: i16,
    pub temp_raw: u16,
    pub temp_deci_c: i16,
    pub gear: u8,
    pub candidate: u8,
    pub gate_distance_pct: u8,
    pub fault_flags: u8,
    pub gate_locked: u8,
    pub node_state: u8,
    pub bad_samples: u8,
    pub cal_source: u8,
    pub _pad: u16,
    pub samples_ok: u32,
    pub i2c_errors: u32,
    pub sensor_reinits: u32,
    pub can_tx_frames: u32,
    pub can_tx_drops: u32,
    pub cal_updates: u32,
    pub last_conversion_time_us: u32,
}

/// `cal_source` values.
pub mod cal_source {
    pub const DEFAULT: u8 = 0;
    pub const FLASH: u8 = 1;
    pub const SWD_WORKING_RAM: u8 = 2;
    pub const XCP: u8 = 3;
}

impl ShifterLiveRam {
    pub const ZEROED: Self = Self {
        x_lsb: 0,
        y_lsb: 0,
        z_lsb: 0,
        temp_raw: 0,
        temp_deci_c: 0,
        gear: ShifterGear::Fault.as_raw(),
        candidate: ShifterGear::Fault.as_raw(),
        gate_distance_pct: u8::MAX,
        fault_flags: 0,
        gate_locked: 0,
        node_state: 0,
        bad_samples: 0,
        cal_source: cal_source::DEFAULT,
        _pad: 0,
        samples_ok: 0,
        i2c_errors: 0,
        sensor_reinits: 0,
        can_tx_frames: 0,
        can_tx_drops: 0,
        cal_updates: 0,
        last_conversion_time_us: 0,
    };

    /// Updates the sample/decision fields (counters are maintained by the firmware).
    pub fn update(&mut self, sample: &MlxSample, status: &ShifterGearStatus, bad_samples: u8) {
        self.x_lsb = sample.x_lsb;
        self.y_lsb = sample.y_lsb;
        self.z_lsb = sample.z_lsb;
        self.temp_raw = sample.temp_raw;
        self.temp_deci_c = sample.temp_deci_c().clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        self.gear = status.gear.as_raw();
        self.candidate = status.candidate.as_raw();
        self.gate_distance_pct = status.gate_distance_pct;
        self.fault_flags = status.fault_flags;
        self.gate_locked = status.gate_locked as u8;
        self.node_state = status.node_state.as_raw();
        self.bad_samples = bad_samples;
    }
}

impl Default for ShifterLiveRam {
    fn default() -> Self {
        Self::ZEROED
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::indexing_slicing, clippy::panic)]
mod tests {
    use super::*;

    fn locked_third() -> GearDecision {
        GearDecision {
            gear: ShifterGear::Third,
            gate_locked: true,
            sensor_ok: true,
            candidate: ShifterGear::Third,
            gate_distance_pct: 10,
            fault_flags: 0,
        }
    }

    #[test]
    fn counter_wraps_and_checksum_valid() {
        let mut p = FramePublisher::new();
        let h = NodeHealth { cal_from_flash: true, ..NodeHealth::default() };
        for i in 0..40u8 {
            let s = p.gear_status(&locked_third(), &h);
            assert_eq!(s.rolling_counter, i & 0x0F);
            assert_eq!(s.node_state, ShifterNodeState::Running);
            let wire = s.encode();
            assert!(ShifterGearStatus::checksum_ok(&wire));
            assert_eq!(ShifterGearStatus::decode(&wire).unwrap().trusted_gear(), ShifterGear::Third);
        }
    }

    #[test]
    fn rtm_fault_forces_gear_fault() {
        let mut p = FramePublisher::new();
        let h = NodeHealth { rtm_timing_fault: true, i2c_errors: 999, ..NodeHealth::default() };
        let s = p.gear_status(&locked_third(), &h);
        assert_eq!(s.gear, ShifterGear::Fault);
        assert!(!s.gate_locked);
        assert_eq!(s.node_state, ShifterNodeState::Fault);
        assert_ne!(s.fault_flags & fault_flags::RTM_TIMING_FAULT, 0);
        assert_eq!(s.i2c_error_count, 255);
    }

    #[test]
    fn can_error_passive_is_degraded() {
        let mut p = FramePublisher::new();
        let h = NodeHealth { can_error_passive: true, can_tec: 140, ..NodeHealth::default() };
        let s = p.gear_status(&locked_third(), &h);
        assert_eq!(s.node_state, ShifterNodeState::Degraded);
        assert_eq!(s.gear, ShifterGear::Third);
        assert_eq!(s.can_tx_error_count, 140);
    }

    #[test]
    fn raw_frame_and_live_ram() {
        let smp = MlxSample { x_lsb: -5, y_lsb: 6, z_lsb: -7, temp_raw: 46_244, saturated: false };
        let raw = FramePublisher::raw_field(&smp);
        assert_eq!(ShifterRawField::decode(&raw.encode()).unwrap(), raw);
        let mut live = ShifterLiveRam::ZEROED;
        let st = FramePublisher::new().gear_status(&locked_third(), &NodeHealth::default());
        live.update(&smp, &st, 0);
        assert_eq!((live.x_lsb, live.gear, live.temp_deci_c), (-5, 3, 350));
    }
}
