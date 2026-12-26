//! `ShifterCal` — the 92-byte calibration image stored in STM32F103 Flash **Page 63**
//! (`CAL_FLASH @ 0x0800_FC00`) and mirrored live in the `WORKING_CAL_RAM` symbol.
//!
//! The struct is `#[repr(C)]` with **no padding** and its in-memory little-endian layout is
//! byte-identical to [`CalibrationImage::to_bytes`] (enforced by `layout_matches_serialization`),
//! so RustTooner can poke individual DWARF fields of `WORKING_CAL_RAM` over SWD and the
//! firmware's `poll_working_cal_ram_if_changed` decodes them with the same codec.
//!
//! Gate index convention (matches the `0x620` gear wire code): `0 = N`, `1..=6`, `7 = R`.
//! A gate with `radius_lsb == 0` is disabled.

use crate::shifter_node::ShifterGear;
use ecu_core::cal::{CalError, CalibrationImage};
use ecu_core::crc::crc32_ieee;

use crate::mlx90393::Mlx90393Config;

/// `"SHFT"` little-endian.
pub const SHIFTER_CAL_MAGIC: u32 = 0x5446_4853;
pub const SHIFTER_CAL_SCHEMA_VERSION: u16 = 1;
pub const SHIFTER_CAL_SIZE: usize = 92;
pub const GATE_COUNT: usize = ShifterGear::GATE_COUNT;

/// Sensor conversions must finish comfortably inside the 10 ms software-timed tick.
pub const MAX_CONVERSION_TIME_US: u32 = 8_000;
/// Upper bound for any gate capture radius / hysteresis (LSB).
pub const MAX_RADIUS_LSB: u16 = 20_000;

/// One gate centroid in raw sensor LSB (after `RES` normalisation) + capture radius.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct GateCal {
    pub x_lsb: i16,
    pub y_lsb: i16,
    pub z_lsb: i16,
    /// Euclidean capture radius (LSB). `0` disables the gate.
    pub radius_lsb: u16,
}

impl GateCal {
    pub const DISABLED: Self = Self { x_lsb: 0, y_lsb: 0, z_lsb: 0, radius_lsb: 0 };

    #[inline]
    pub const fn enabled(&self) -> bool {
        self.radius_lsb != 0
    }

    /// Squared Euclidean distance (LSB²) from `(x, y, z)` to this centroid.
    #[inline]
    pub fn distance_sq(&self, x: i16, y: i16, z: i16) -> u64 {
        let dx = (x as i64 - self.x_lsb as i64).unsigned_abs();
        let dy = (y as i64 - self.y_lsb as i64).unsigned_abs();
        let dz = (z as i64 - self.z_lsb as i64).unsigned_abs();
        dx * dx + dy * dy + dz * dz
    }
}

/// Page 63 calibration image (see module docs for layout rules).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ShifterCal {
    pub magic: u32,
    pub schema_version: u16,
    pub block_size: u16,
    // --- MLX90393 configuration ---
    pub gain_sel: u8,
    pub resolution: u8,
    pub osr: u8,
    pub dig_filt: u8,
    pub hallconf: u8,
    pub osr2: u8,
    // --- Classifier tuning ---
    /// Consecutive samples a candidate gate must persist before it locks (`1..=50`, 10 ms each).
    pub debounce_samples: u8,
    /// Consecutive bad/implausible samples tolerated (holding the last gear) before `Fault`.
    pub stale_limit_samples: u8,
    /// Extra radius a locked gate keeps before it unlocks (LSB).
    pub hysteresis_lsb: u16,
    pub reserved0: u16,
    /// Plausible field magnitude window (LSB); outside -> `FIELD_WEAK` / `FIELD_STRONG`.
    pub field_mag_min_lsb: u16,
    pub field_mag_max_lsb: u16,
    /// Gate centroids, index `0 = N`, `1..=6`, `7 = R`.
    pub gates: [GateCal; GATE_COUNT],
    pub crc32: u32,
}

const OFF_GATES: usize = 24;
const OFF_CRC: usize = SHIFTER_CAL_SIZE - 4;

impl ShifterCal {
    /// Built-in fallback used when Page 63 is erased/corrupt: sensor runs with the bring-up
    /// config so raw X/Y/Z can be captured, but **all gates are disabled** (gear = `Fault`).
    pub const DEFAULT: Self = Self {
        magic: SHIFTER_CAL_MAGIC,
        schema_version: SHIFTER_CAL_SCHEMA_VERSION,
        block_size: SHIFTER_CAL_SIZE as u16,
        gain_sel: Mlx90393Config::DEFAULT.gain_sel,
        resolution: Mlx90393Config::DEFAULT.resolution,
        osr: Mlx90393Config::DEFAULT.osr,
        dig_filt: Mlx90393Config::DEFAULT.dig_filt,
        hallconf: Mlx90393Config::DEFAULT.hallconf,
        osr2: Mlx90393Config::DEFAULT.osr2,
        debounce_samples: 3,
        stale_limit_samples: 5,
        hysteresis_lsb: 150,
        reserved0: 0,
        field_mag_min_lsb: 200,
        field_mag_max_lsb: 30_000,
        gates: [GateCal::DISABLED; GATE_COUNT],
        crc32: 0,
    };

    /// MLX90393 register configuration selected by this image.
    pub const fn sensor_config(&self) -> Mlx90393Config {
        Mlx90393Config {
            gain_sel: self.gain_sel,
            hallconf: self.hallconf,
            resolution: self.resolution,
            osr: self.osr,
            osr2: self.osr2,
            dig_filt: self.dig_filt,
        }
    }

    /// `true` when at least one gate is enabled (otherwise the node never reports a gear).
    pub fn has_gates(&self) -> bool {
        self.gates.iter().any(GateCal::enabled)
    }

    /// Gate by index (`0 = N`, `1..=6`, `7 = R`).
    #[inline]
    pub fn gate(&self, idx: usize) -> Option<&GateCal> {
        self.gates.get(idx)
    }

    /// Default image serialized to little-endian bytes with a compile-time IEEE CRC-32.
    pub const DEFAULT_WITH_CRC_BYTES: [u8; SHIFTER_CAL_SIZE] = Self::default_bytes_with_crc();

    /// Encodes [`Self::DEFAULT`] with its trailing IEEE CRC-32 at compile time.
    const fn default_bytes_with_crc() -> [u8; SHIFTER_CAL_SIZE] {
        let d = Self::DEFAULT;
        let [m0, m1, m2, m3] = d.magic.to_le_bytes();
        let [v0, v1] = d.schema_version.to_le_bytes();
        let [s0, s1] = d.block_size.to_le_bytes();
        let [h0, h1] = d.hysteresis_lsb.to_le_bytes();
        let [r0, r1] = d.reserved0.to_le_bytes();
        let [fmin0, fmin1] = d.field_mag_min_lsb.to_le_bytes();
        let [fmax0, fmax1] = d.field_mag_max_lsb.to_le_bytes();
        let hdr_and_gates: [u8; OFF_CRC] = [
            m0, m1, m2, m3,
            v0, v1,
            s0, s1,
            d.gain_sel, d.resolution, d.osr, d.dig_filt,
            d.hallconf, d.osr2, d.debounce_samples, d.stale_limit_samples,
            h0, h1,
            r0, r1,
            fmin0, fmin1,
            fmax0, fmax1,
            // 8 * GateCal::DISABLED (64 zero bytes)
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
        ];
        let [c0, c1, c2, c3] = crc32_ieee_const(&hdr_and_gates).to_le_bytes();
        [
            m0, m1, m2, m3,
            v0, v1,
            s0, s1,
            d.gain_sel, d.resolution, d.osr, d.dig_filt,
            d.hallconf, d.osr2, d.debounce_samples, d.stale_limit_samples,
            h0, h1,
            r0, r1,
            fmin0, fmin1,
            fmax0, fmax1,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            c0, c1, c2, c3,
        ]
    }

    /// Default image with a freshly stamped CRC.
    pub fn default_with_crc() -> Self {
        let mut c = Self::DEFAULT;
        c.refresh_crc();
        c
    }
}

const fn crc32_ieee_const(mut data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    while let Some((&byte, rest)) = data.split_first() {
        crc ^= byte as u32;
        let mut bit = 0;
        while bit < 8 {
            let mask = if (crc & 1) != 0 { 0xEDB8_8320 } else { 0 };
            crc = (crc >> 1) ^ mask;
            bit += 1;
        }
        data = rest;
    }
    !crc
}

impl Default for ShifterCal {
    fn default() -> Self {
        Self::default_with_crc()
    }
}

fn put_u16(buf: &mut [u8; SHIFTER_CAL_SIZE], off: usize, v: u16) {
    if let Some(s) = buf.get_mut(off..off + 2) {
        s.copy_from_slice(&v.to_le_bytes());
    }
}

fn put_u32(buf: &mut [u8; SHIFTER_CAL_SIZE], off: usize, v: u32) {
    if let Some(s) = buf.get_mut(off..off + 4) {
        s.copy_from_slice(&v.to_le_bytes());
    }
}

fn get_u8(b: &[u8], off: usize) -> u8 {
    b.get(off).copied().unwrap_or(0)
}

fn get_u16(b: &[u8], off: usize) -> u16 {
    match b.get(off..off + 2) {
        Some(&[l, h]) => u16::from_le_bytes([l, h]),
        _ => 0,
    }
}

fn get_u32(b: &[u8], off: usize) -> u32 {
    match b.get(off..off + 4) {
        Some(&[a, b1, c, d]) => u32::from_le_bytes([a, b1, c, d]),
        _ => 0,
    }
}

impl CalibrationImage<SHIFTER_CAL_SIZE> for ShifterCal {
    fn to_bytes(&self) -> [u8; SHIFTER_CAL_SIZE] {
        let mut b = [0u8; SHIFTER_CAL_SIZE];
        put_u32(&mut b, 0, self.magic);
        put_u16(&mut b, 4, self.schema_version);
        put_u16(&mut b, 6, self.block_size);
        let bytes8 = [
            self.gain_sel,
            self.resolution,
            self.osr,
            self.dig_filt,
            self.hallconf,
            self.osr2,
            self.debounce_samples,
            self.stale_limit_samples,
        ];
        if let Some(s) = b.get_mut(8..16) {
            s.copy_from_slice(&bytes8);
        }
        put_u16(&mut b, 16, self.hysteresis_lsb);
        put_u16(&mut b, 18, self.reserved0);
        put_u16(&mut b, 20, self.field_mag_min_lsb);
        put_u16(&mut b, 22, self.field_mag_max_lsb);
        for (i, g) in self.gates.iter().enumerate() {
            let off = OFF_GATES + i * 8;
            put_u16(&mut b, off, g.x_lsb as u16);
            put_u16(&mut b, off + 2, g.y_lsb as u16);
            put_u16(&mut b, off + 4, g.z_lsb as u16);
            put_u16(&mut b, off + 6, g.radius_lsb);
        }
        put_u32(&mut b, OFF_CRC, self.crc32);
        b
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self, CalError> {
        if bytes.len() < SHIFTER_CAL_SIZE {
            return Err(CalError::InvalidLength);
        }
        let magic = get_u32(bytes, 0);
        if magic != SHIFTER_CAL_MAGIC {
            return Err(CalError::InvalidMagic(magic));
        }
        let version = get_u16(bytes, 4);
        let size = get_u16(bytes, 6);
        if version != SHIFTER_CAL_SCHEMA_VERSION || size as usize != SHIFTER_CAL_SIZE {
            return Err(CalError::SchemaMismatch { version, size });
        }
        let expected = get_u32(bytes, OFF_CRC);
        let actual = crc32_ieee(bytes.get(..OFF_CRC).unwrap_or(&[]));
        if expected != actual {
            return Err(CalError::CrcMismatch { expected, actual });
        }
        let mut gates = [GateCal::DISABLED; GATE_COUNT];
        for (i, g) in gates.iter_mut().enumerate() {
            let off = OFF_GATES + i * 8;
            *g = GateCal {
                x_lsb: get_u16(bytes, off) as i16,
                y_lsb: get_u16(bytes, off + 2) as i16,
                z_lsb: get_u16(bytes, off + 4) as i16,
                radius_lsb: get_u16(bytes, off + 6),
            };
        }
        let cal = Self {
            magic,
            schema_version: version,
            block_size: size,
            gain_sel: get_u8(bytes, 8),
            resolution: get_u8(bytes, 9),
            osr: get_u8(bytes, 10),
            dig_filt: get_u8(bytes, 11),
            hallconf: get_u8(bytes, 12),
            osr2: get_u8(bytes, 13),
            debounce_samples: get_u8(bytes, 14),
            stale_limit_samples: get_u8(bytes, 15),
            hysteresis_lsb: get_u16(bytes, 16),
            reserved0: get_u16(bytes, 18),
            field_mag_min_lsb: get_u16(bytes, 20),
            field_mag_max_lsb: get_u16(bytes, 22),
            gates,
            crc32: expected,
        };
        cal.validate_bounds()?;
        Ok(cal)
    }

    /// Physical/safety bounds:
    /// - valid MLX90393 config with `T_CONV <= 8 ms` (fits the 10 ms pipelined tick),
    /// - `debounce 1..=50`, `stale 1..=100`, `0 < mag_min < mag_max`,
    /// - radii / hysteresis `<= 20000 LSB`,
    /// - **enabled gates must not overlap**: `|c_i - c_j| > r_i + r_j` for every pair, so a
    ///   sample can never be inside two capture spheres.
    fn validate_bounds(&self) -> Result<(), CalError> {
        let cfg = self.sensor_config();
        if !cfg.is_valid() || cfg.conversion_time_us() > MAX_CONVERSION_TIME_US {
            return Err(CalError::OutOfRange);
        }
        if !(1..=50).contains(&self.debounce_samples) || !(1..=100).contains(&self.stale_limit_samples) {
            return Err(CalError::OutOfRange);
        }
        if self.field_mag_min_lsb == 0 || self.field_mag_min_lsb >= self.field_mag_max_lsb {
            return Err(CalError::OutOfRange);
        }
        if self.hysteresis_lsb > MAX_RADIUS_LSB {
            return Err(CalError::OutOfRange);
        }
        for (i, a) in self.gates.iter().enumerate() {
            if a.radius_lsb > MAX_RADIUS_LSB {
                return Err(CalError::OutOfRange);
            }
            if !a.enabled() {
                continue;
            }
            for b in self.gates.iter().skip(i + 1).filter(|g| g.enabled()) {
                let reach = a.radius_lsb as u64 + b.radius_lsb as u64;
                if a.distance_sq(b.x_lsb, b.y_lsb, b.z_lsb) <= reach * reach {
                    return Err(CalError::OutOfRange);
                }
            }
        }
        Ok(())
    }

    fn refresh_crc(&mut self) {
        self.magic = SHIFTER_CAL_MAGIC;
        self.schema_version = SHIFTER_CAL_SCHEMA_VERSION;
        self.block_size = SHIFTER_CAL_SIZE as u16;
        let b = self.to_bytes();
        self.crc32 = crc32_ieee(b.get(..OFF_CRC).unwrap_or(&[]));
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::indexing_slicing, clippy::panic)]
pub(crate) mod tests {
    use super::*;
    use core::mem::{offset_of, size_of};

    pub(crate) fn sample_cal() -> ShifterCal {
        // Synthetic H-pattern: X = rail (left..right), Y = fore/aft, Z ~ constant.
        let g = |x: i16, y: i16| GateCal { x_lsb: x, y_lsb: y, z_lsb: 1000, radius_lsb: 600 };
        let mut c = ShifterCal::DEFAULT;
        c.gates = [
            g(0, 0),         // N
            g(-3000, 3000),  // 1
            g(-3000, -3000), // 2
            g(0, 3000),      // 3
            g(0, -3000),     // 4
            g(3000, 3000),   // 5
            g(3000, -3000),  // 6
            g(6000, -3000),  // R (right of 6 on TR3160)
        ];
        c.refresh_crc();
        c
    }

    #[test]
    fn layout_matches_serialization() {
        assert_eq!(size_of::<ShifterCal>(), SHIFTER_CAL_SIZE);
        assert_eq!(size_of::<GateCal>(), 8);
        assert_eq!(offset_of!(ShifterCal, schema_version), 4);
        assert_eq!(offset_of!(ShifterCal, block_size), 6);
        assert_eq!(offset_of!(ShifterCal, gain_sel), 8);
        assert_eq!(offset_of!(ShifterCal, osr2), 13);
        assert_eq!(offset_of!(ShifterCal, stale_limit_samples), 15);
        assert_eq!(offset_of!(ShifterCal, hysteresis_lsb), 16);
        assert_eq!(offset_of!(ShifterCal, field_mag_min_lsb), 20);
        assert_eq!(offset_of!(ShifterCal, field_mag_max_lsb), 22);
        assert_eq!(offset_of!(ShifterCal, gates), OFF_GATES);
        assert_eq!(offset_of!(ShifterCal, crc32), OFF_CRC);
        assert_eq!(offset_of!(GateCal, radius_lsb), 6);
    }

    #[test]
    fn roundtrip_and_crc() {
        let c = sample_cal();
        let b = c.to_bytes();
        assert_eq!(ShifterCal::from_bytes(&b).unwrap(), c);
        let mut corrupt = b;
        corrupt[30] ^= 0x01;
        assert!(matches!(ShifterCal::from_bytes(&corrupt), Err(CalError::CrcMismatch { .. })));
    }

    #[test]
    fn erased_flash_rejected() {
        assert!(matches!(ShifterCal::from_bytes(&[0xFF; 1024]), Err(CalError::InvalidMagic(0xFFFF_FFFF))));
        assert_eq!(ShifterCal::from_bytes(&[0u8; 10]), Err(CalError::InvalidLength));
    }

    #[test]
    fn default_is_valid_but_has_no_gates() {
        let d = ShifterCal::default_with_crc();
        assert!(d.validate_bounds().is_ok());
        assert!(!d.has_gates());
        assert_eq!(ShifterCal::from_bytes(&d.to_bytes()).unwrap(), d);
    }

    #[test]
    fn overlapping_gates_rejected() {
        let mut c = sample_cal();
        c.gates[3].radius_lsb = 2500; // N (0,0) <-> 3 (0,3000): 600 + 2500 > 3000
        assert_eq!(c.validate_bounds(), Err(CalError::OutOfRange));
    }

    #[test]
    fn slow_sensor_config_rejected() {
        let mut c = sample_cal();
        c.osr = 3;
        c.dig_filt = 5;
        assert_eq!(c.validate_bounds(), Err(CalError::OutOfRange));
    }

    #[test]
    fn tuning_bounds_enforced() {
        for f in [
            |c: &mut ShifterCal| c.debounce_samples = 0,
            |c: &mut ShifterCal| c.stale_limit_samples = 0,
            |c: &mut ShifterCal| c.field_mag_min_lsb = c.field_mag_max_lsb,
            |c: &mut ShifterCal| c.hysteresis_lsb = MAX_RADIUS_LSB + 1,
            |c: &mut ShifterCal| c.hallconf = 3,
        ] {
            let mut c = sample_cal();
            f(&mut c);
            assert_eq!(c.validate_bounds(), Err(CalError::OutOfRange));
        }
    }

    #[test]
    fn default_bytes_const_matches_runtime_crc() {
        assert_eq!(ShifterCal::DEFAULT_WITH_CRC_BYTES, ShifterCal::default_with_crc().to_bytes());
    }
}
