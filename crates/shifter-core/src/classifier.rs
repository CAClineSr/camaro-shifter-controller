//! 3D nearest-centroid TR3160 gate classifier with capture radius, hysteresis, debounce,
//! field plausibility, and stale-sample hold/fault logic. Integer-only (Cortex-M3, no FPU).

use crate::shifter_node::{fault_flags, ShifterGear};

use crate::cal::{ShifterCal, GATE_COUNT};
use crate::mlx90393::MlxSample;

/// Outcome of one 10 ms sensor read as seen by the classifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorReading {
    Sample(MlxSample),
    /// I²C / status failure this tick (`SENSOR_COMM`).
    CommError,
    /// Sensor reset detected / re-initialising (`SENSOR_RESET`).
    Resetting,
}

/// Classifier output for one tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GearDecision {
    pub gear: ShifterGear,
    pub gate_locked: bool,
    pub sensor_ok: bool,
    pub candidate: ShifterGear,
    /// Distance to the nearest enabled gate centre as % of its radius (saturating at 255).
    pub gate_distance_pct: u8,
    /// Sensor/classifier-level [`fault_flags`] (CAN/RTM flags are OR-ed in by the node).
    pub fault_flags: u8,
}

impl GearDecision {
    pub const FAULT: Self = Self {
        gear: ShifterGear::Fault,
        gate_locked: false,
        sensor_ok: false,
        candidate: ShifterGear::Fault,
        gate_distance_pct: u8::MAX,
        fault_flags: 0,
    };
}

/// Integer square root (floor) for `u64`, bounded 32 iterations.
pub fn isqrt_u64(n: u64) -> u64 {
    if n < 2 {
        return n;
    }
    let mut x: u64 = 0;
    let mut bit: u64 = 1 << 62;
    while bit > n {
        bit >>= 2;
    }
    let mut rem = n;
    while bit != 0 {
        if rem >= x + bit {
            rem -= x + bit;
            x = (x >> 1) + bit;
        } else {
            x >>= 1;
        }
        bit >>= 2;
    }
    x
}

/// Nearest enabled gate: `(index, distance², radius)`.
fn nearest_gate(cal: &ShifterCal, s: &MlxSample) -> Option<(usize, u64, u16)> {
    let mut best: Option<(usize, u64, u16)> = None;
    for (i, g) in cal.gates.iter().enumerate().filter(|(_, g)| g.enabled()) {
        let d2 = g.distance_sq(s.x_lsb, s.y_lsb, s.z_lsb);
        match best {
            Some((_, bd2, _)) if bd2 <= d2 => {}
            _ => best = Some((i, d2, g.radius_lsb)),
        }
    }
    best
}

#[inline]
fn within(d2: u64, radius: u64) -> bool {
    d2 <= radius * radius
}

fn distance_pct(d2: u64, radius: u16) -> u8 {
    if radius == 0 {
        return u8::MAX;
    }
    let pct = isqrt_u64(d2).saturating_mul(100) / radius as u64;
    pct.min(u8::MAX as u64) as u8
}

/// Field plausibility flags for a sample (`FIELD_WEAK` / `FIELD_STRONG`).
pub fn plausibility_flags(cal: &ShifterCal, s: &MlxSample) -> u8 {
    let mag2 = s.magnitude_sq();
    let min = cal.field_mag_min_lsb as u64;
    let max = cal.field_mag_max_lsb as u64;
    let mut f = 0;
    if mag2 < min * min {
        f |= fault_flags::FIELD_WEAK;
    }
    if s.saturated || mag2 > max * max {
        f |= fault_flags::FIELD_STRONG;
    }
    f
}

/// Stateful classifier (one per node).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GearClassifier {
    locked: Option<usize>,
    candidate: Option<usize>,
    candidate_count: u8,
    bad_samples: u8,
    last: GearDecision,
}

impl Default for GearClassifier {
    fn default() -> Self {
        Self::new()
    }
}

impl GearClassifier {
    pub const fn new() -> Self {
        Self { locked: None, candidate: None, candidate_count: 0, bad_samples: 0, last: GearDecision::FAULT }
    }

    /// Drops lock/debounce state (call after a calibration change).
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    #[inline]
    pub const fn last(&self) -> &GearDecision {
        &self.last
    }

    /// Consecutive bad samples currently counted against the stale limit.
    #[inline]
    pub const fn bad_samples(&self) -> u8 {
        self.bad_samples
    }

    /// Runs one 10 ms classification step.
    pub fn step(&mut self, cal: &ShifterCal, reading: &SensorReading) -> GearDecision {
        let (sample, bad_flags) = match reading {
            SensorReading::Sample(s) => {
                let f = plausibility_flags(cal, s);
                (if f == 0 { Some(*s) } else { None }, f)
            }
            SensorReading::CommError => (None, fault_flags::SENSOR_COMM),
            SensorReading::Resetting => (None, fault_flags::SENSOR_RESET),
        };

        let cal_flag = if cal.has_gates() { 0 } else { fault_flags::CAL_DEFAULT };

        let Some(s) = sample else {
            return self.on_bad_sample(cal, bad_flags | cal_flag);
        };
        self.bad_samples = 0;

        if cal_flag != 0 {
            self.locked = None;
            self.candidate = None;
            self.candidate_count = 0;
            self.last = GearDecision { sensor_ok: true, fault_flags: cal_flag, ..GearDecision::FAULT };
            return self.last;
        }

        let nearest = nearest_gate(cal, &s);
        let (cand_idx, pct) = match nearest {
            Some((i, d2, r)) => (within(d2, r as u64).then_some(i), distance_pct(d2, r)),
            None => (None, u8::MAX),
        };

        // Hysteresis: a locked gate holds until the lever leaves radius + hysteresis.
        if let Some(l) = self.locked {
            let keep = cal.gate(l).is_some_and(|g| {
                g.enabled()
                    && within(
                        g.distance_sq(s.x_lsb, s.y_lsb, s.z_lsb),
                        g.radius_lsb as u64 + cal.hysteresis_lsb as u64,
                    )
            });
            if !keep {
                self.locked = None;
                self.candidate = None;
                self.candidate_count = 0;
            }
        }

        // Debounce into a new gate.
        if self.locked.is_none() {
            if cand_idx == self.candidate {
                self.candidate_count = self.candidate_count.saturating_add(1);
            } else {
                self.candidate = cand_idx;
                self.candidate_count = 1;
            }
            if let Some(c) = cand_idx {
                if self.candidate_count >= cal.debounce_samples {
                    self.locked = Some(c);
                }
            }
        }

        let gear = match self.locked {
            Some(l) if l < GATE_COUNT => ShifterGear::from_gate_index(l),
            _ => ShifterGear::Transit,
        };
        self.last = GearDecision {
            gear,
            gate_locked: self.locked.is_some(),
            sensor_ok: true,
            candidate: cand_idx.map_or(ShifterGear::Transit, ShifterGear::from_gate_index),
            gate_distance_pct: pct,
            fault_flags: 0,
        };
        self.last
    }

    fn on_bad_sample(&mut self, cal: &ShifterCal, flags: u8) -> GearDecision {
        self.bad_samples = self.bad_samples.saturating_add(1);
        self.candidate = None;
        self.candidate_count = 0;
        if self.bad_samples >= cal.stale_limit_samples {
            self.locked = None;
            self.last = GearDecision { fault_flags: flags | fault_flags::SENSOR_STALE, ..GearDecision::FAULT };
        } else {
            // Short dropout: hold the last gear, but advertise the sample as not OK.
            self.last = GearDecision { sensor_ok: false, fault_flags: flags, ..self.last };
        }
        self.last
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::indexing_slicing, clippy::panic)]
mod tests {
    use super::*;
    use crate::cal::tests::sample_cal;

    fn at(x: i16, y: i16) -> SensorReading {
        SensorReading::Sample(MlxSample { x_lsb: x, y_lsb: y, z_lsb: 1000, temp_raw: 46_244, saturated: false })
    }

    fn run(c: &mut GearClassifier, cal: &ShifterCal, r: SensorReading, n: usize) -> GearDecision {
        let mut d = GearDecision::FAULT;
        for _ in 0..n {
            d = c.step(cal, &r);
        }
        d
    }

    #[test]
    fn isqrt_exact_and_floor() {
        for n in [0u64, 1, 2, 3, 4, 15, 16, 17, 1 << 40, u32::MAX as u64 * 3] {
            let r = isqrt_u64(n);
            assert!(r * r <= n && (r + 1) * (r + 1) > n, "n={n}");
        }
    }

    #[test]
    fn debounces_into_each_gate() {
        let cal = sample_cal();
        let expect = [
            ((0, 0), ShifterGear::Neutral),
            ((-3000, 3000), ShifterGear::First),
            ((-3000, -3000), ShifterGear::Second),
            ((0, 3000), ShifterGear::Third),
            ((0, -3000), ShifterGear::Fourth),
            ((3000, 3000), ShifterGear::Fifth),
            ((3000, -3000), ShifterGear::Sixth),
            ((6000, -3000), ShifterGear::Reverse),
        ];
        for ((x, y), gear) in expect {
            let mut c = GearClassifier::new();
            let d = run(&mut c, &cal, at(x + 50, y - 50), 2);
            assert_eq!(d.gear, ShifterGear::Transit, "not yet debounced");
            assert_eq!(d.candidate, gear);
            let d = c.step(&cal, &at(x + 50, y - 50));
            assert_eq!(d.gear, gear);
            assert!(d.gate_locked && d.sensor_ok);
            assert!(d.gate_distance_pct < 20);
        }
    }

    #[test]
    fn between_gates_is_transit() {
        let cal = sample_cal();
        let mut c = GearClassifier::new();
        let d = run(&mut c, &cal, at(-1500, 1500), 10);
        assert_eq!(d.gear, ShifterGear::Transit);
        assert_eq!(d.candidate, ShifterGear::Transit);
        assert!(!d.gate_locked && d.sensor_ok);
        assert!(d.gate_distance_pct > 100);
    }

    #[test]
    fn hysteresis_holds_lock_then_releases() {
        let cal = sample_cal(); // radius 600, hysteresis 150
        let mut c = GearClassifier::new();
        run(&mut c, &cal, at(0, 3000), 3);
        assert_eq!(c.last().gear, ShifterGear::Third);
        // 700 LSB from centre: outside radius but inside radius + hysteresis -> stays locked.
        let d = c.step(&cal, &at(0, 2300));
        assert_eq!((d.gear, d.candidate), (ShifterGear::Third, ShifterGear::Transit));
        // 800 LSB: unlocks immediately.
        let d = c.step(&cal, &at(0, 2200));
        assert_eq!(d.gear, ShifterGear::Transit);
        assert!(!d.gate_locked);
    }

    #[test]
    fn glitch_resets_debounce() {
        let cal = sample_cal();
        let mut c = GearClassifier::new();
        run(&mut c, &cal, at(0, 0), 2);
        c.step(&cal, &at(-3000, 3000));
        let d = run(&mut c, &cal, at(0, 0), 2);
        assert_eq!(d.gear, ShifterGear::Transit);
        assert_eq!(c.step(&cal, &at(0, 0)).gear, ShifterGear::Neutral);
    }

    #[test]
    fn short_dropout_holds_then_faults() {
        let cal = sample_cal(); // stale limit 5
        let mut c = GearClassifier::new();
        run(&mut c, &cal, at(3000, -3000), 3);
        for _ in 0..4 {
            let d = c.step(&cal, &SensorReading::CommError);
            assert_eq!(d.gear, ShifterGear::Sixth);
            assert!(!d.sensor_ok);
            assert_eq!(d.fault_flags, fault_flags::SENSOR_COMM);
        }
        let d = c.step(&cal, &SensorReading::CommError);
        assert_eq!(d.gear, ShifterGear::Fault);
        assert_ne!(d.fault_flags & fault_flags::SENSOR_STALE, 0);
        // Recovery requires a fresh debounce.
        assert_eq!(c.step(&cal, &at(3000, -3000)).gear, ShifterGear::Transit);
        assert_eq!(run(&mut c, &cal, at(3000, -3000), 2).gear, ShifterGear::Sixth);
    }

    #[test]
    fn implausible_field_counts_as_bad_sample() {
        let cal = sample_cal();
        let mut c = GearClassifier::new();
        let weak = SensorReading::Sample(MlxSample { x_lsb: 10, y_lsb: 10, z_lsb: 10, ..MlxSample::default() });
        let d = run(&mut c, &cal, weak, 5);
        assert_eq!(d.gear, ShifterGear::Fault);
        assert_ne!(d.fault_flags & fault_flags::FIELD_WEAK, 0);
        let sat = SensorReading::Sample(MlxSample { x_lsb: i16::MAX, saturated: true, ..MlxSample::default() });
        assert_ne!(c.step(&cal, &sat).fault_flags & fault_flags::FIELD_STRONG, 0);
    }

    #[test]
    fn default_cal_never_reports_a_gear() {
        let cal = ShifterCal::default_with_crc();
        let mut c = GearClassifier::new();
        let d = run(&mut c, &cal, at(0, 0), 20);
        assert_eq!(d.gear, ShifterGear::Fault);
        assert!(d.sensor_ok);
        assert_eq!(d.fault_flags, fault_flags::CAL_DEFAULT);
    }
}
