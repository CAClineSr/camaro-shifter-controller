//! Melexis **MLX90393** 3-axis Hall magnetometer — pure protocol layer + blocking I²C driver
//! over `embedded-hal 0.2` traits (no HAL, no delays, no heap).
//!
//! The firmware drives it **software-timed / pipelined** (no `DRDY`/`INT` pin):
//! every 10 ms tick it issues `RM` (read the conversion started on the previous tick) and then
//! `SM` (start the next single measurement). [`Mlx90393Config::conversion_time_us`] is bounded by
//! the calibration validator so a conversion always completes well inside one tick.
//!
//! Command set (I²C, every command answers with a status byte first):
//!
//! | Cmd | Byte | Response |
//! |---|---|---|
//! | `SM` start single measurement | `0x3` ‖ `zyxt` | status |
//! | `RM` read measurement | `0x4` ‖ `zyxt` | status, `T`, `X`, `Y`, `Z` (big-endian words) |
//! | `RR` read register | `0x50`, `addr << 2` | status, `D[15:8]`, `D[7:0]` |
//! | `WR` write register | `0x60`, `D[15:8]`, `D[7:0]`, `addr << 2` | status |
//! | `EX` exit mode | `0x80` | status |
//! | `RT` reset | `0xF0` | status |

use embedded_hal_02::blocking::i2c::{Write, WriteRead};

/// Default 7-bit I²C address with `A1 = A0 = 0` (`0x0C`).
pub const MLX90393_DEFAULT_ADDR: u8 = 0x0C;

/// Lowest factory 7-bit I²C address (`MLX90393-...-011`, `A1=A0=0`).
pub const MLX90393_MIN_ADDR: u8 = 0x0C;
/// Highest factory 7-bit I²C address (`MLX90393-...-014`, `A1=A0=1`).
pub const MLX90393_MAX_ADDR: u8 = 0x1B;

/// Advances through all 16 factory MLX90393 7-bit I²C addresses (`0x0C..=0x1B`).
#[inline]
pub const fn next_mlx90393_addr(addr: u8) -> u8 {
    if addr >= MLX90393_MIN_ADDR && addr < MLX90393_MAX_ADDR {
        addr + 1
    } else {
        MLX90393_MIN_ADDR
    }
}

/// `zyxt` selection nibble: all three axes + temperature.
pub const AXES_TXYZ: u8 = 0x0F;

pub const CMD_START_BURST: u8 = 0x10;
pub const CMD_START_WOC: u8 = 0x20;
pub const CMD_START_SINGLE: u8 = 0x30;
pub const CMD_READ_MEASUREMENT: u8 = 0x40;
pub const CMD_READ_REGISTER: u8 = 0x50;
pub const CMD_WRITE_REGISTER: u8 = 0x60;
pub const CMD_EXIT: u8 = 0x80;
pub const CMD_MEMORY_RECALL: u8 = 0xD0;
pub const CMD_RESET: u8 = 0xF0;

/// Minimum wait after [`CMD_RESET`] before the next command (datasheet: ~1.5 ms; padded).
pub const RESET_SETTLE_US: u32 = 2_000;

/// Volatile register addresses.
pub const REG_CONF1: u8 = 0x00;
pub const REG_CONF2: u8 = 0x01;
pub const REG_CONF3: u8 = 0x02;

// REG_CONF1 (0x00) fields
const CONF1_HALLCONF_MASK: u16 = 0x000F;
const CONF1_GAIN_SHIFT: u16 = 4;
const CONF1_GAIN_MASK: u16 = 0x0007 << CONF1_GAIN_SHIFT;
const CONF1_Z_SERIES: u16 = 1 << 7;
const CONF1_BIST: u16 = 1 << 8;
// REG_CONF2 (0x01) fields
const CONF2_BURST_DATA_RATE_MASK: u16 = 0x003F;
const CONF2_BURST_SEL_MASK: u16 = 0x000F << 6;
const CONF2_TCMP_EN: u16 = 1 << 10;
const CONF2_EXT_TRG: u16 = 1 << 11;
const CONF2_WOC_DIFF: u16 = 1 << 12;
const CONF2_TRIG_INT_SEL: u16 = 1 << 15;
// REG_CONF3 (0x02) fields
const CONF3_OSR_MASK: u16 = 0x0003;
const CONF3_DIG_FILT_SHIFT: u16 = 2;
const CONF3_RES_X_SHIFT: u16 = 5;
const CONF3_RES_Y_SHIFT: u16 = 7;
const CONF3_RES_Z_SHIFT: u16 = 9;
const CONF3_OSR2_SHIFT: u16 = 11;
const CONF3_DEFINED_MASK: u16 = 0x1FFF;

/// Decoded MLX90393 status byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MlxStatus(pub u8);

impl MlxStatus {
    #[inline]
    pub const fn burst_mode(self) -> bool {
        self.0 & 0x80 != 0
    }
    #[inline]
    pub const fn woc_mode(self) -> bool {
        self.0 & 0x40 != 0
    }
    #[inline]
    pub const fn single_mode(self) -> bool {
        self.0 & 0x20 != 0
    }
    /// `ERROR`: command rejected / invalid sequence (e.g., `RM` with no conversion pending).
    #[inline]
    pub const fn error(self) -> bool {
        self.0 & 0x10 != 0
    }
    /// `SED`: single-bit ECC error detected (and corrected) in on-chip memory.
    #[inline]
    pub const fn single_error_detected(self) -> bool {
        self.0 & 0x08 != 0
    }
    /// `RS`: device has reset since the last command (power glitch / POR) — must re-configure.
    #[inline]
    pub const fn reset_occurred(self) -> bool {
        self.0 & 0x04 != 0
    }
    /// Number of data **bytes** following the status byte (`2 * D[1:0] + 2`) for `RM`/`RR`.
    #[inline]
    pub const fn data_bytes(self) -> u8 {
        2 * (self.0 & 0x03) + 2
    }
}

/// Analog/digital configuration programmed into the volatile registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mlx90393Config {
    /// `GAIN_SEL` `0..=7` (`0` = widest range / coarsest µT/LSB).
    pub gain_sel: u8,
    /// `HALLCONF`: `0xC` (default) or `0x0`.
    pub hallconf: u8,
    /// `RES_X = RES_Y = RES_Z` `0..=3`.
    pub resolution: u8,
    /// Magnetic oversampling `OSR` `0..=3`.
    pub osr: u8,
    /// Temperature oversampling `OSR2` `0..=3`.
    pub osr2: u8,
    /// Digital filter `DIG_FILT` `0..=7`.
    pub dig_filt: u8,
}

/// Fixed wake-up/standby overhead added to the datasheet `T_CONV` sum (µs).
pub const CONVERSION_OVERHEAD_US: u32 = 300;

impl Mlx90393Config {
    /// Bring-up default: widest field range (`GAIN_SEL=0`, `RES=1`), `OSR=1`, `DIG_FILT=2`
    /// (≈ 3.1 ms for T+X+Y+Z).
    pub const DEFAULT: Self = Self {
        gain_sel: 0,
        hallconf: 0x0C,
        resolution: 1,
        osr: 1,
        osr2: 0,
        dig_filt: 2,
    };

    /// `true` when every field is in range and the `OSR`/`DIG_FILT` combination is permitted
    /// (datasheet: `OSR=0 & DIG_FILT<2` and `OSR=1 & DIG_FILT=0` are not allowed).
    pub const fn is_valid(&self) -> bool {
        let ranges = self.gain_sel <= 7
            && (self.hallconf == 0x0C || self.hallconf == 0x00)
            && self.resolution <= 3
            && self.osr <= 3
            && self.osr2 <= 3
            && self.dig_filt <= 7;
        let combo_ok = !((self.osr == 0 && self.dig_filt < 2) || (self.osr == 1 && self.dig_filt == 0));
        ranges && combo_ok
    }

    /// Worst-case single-measurement conversion time for T+X+Y+Z (µs):
    /// `3 * (67 + 64 * 2^OSR * (2 + 2^DIG_FILT)) + (67 + 192 * 2^OSR2) + overhead`.
    pub const fn conversion_time_us(&self) -> u32 {
        let osr = (self.osr & 0x03) as u32;
        let osr2 = (self.osr2 & 0x03) as u32;
        let filt = (self.dig_filt & 0x07) as u32;
        let per_axis = 67 + 64 * (1 << osr) * (2 + (1 << filt));
        let temp = 67 + 192 * (1 << osr2);
        3 * per_axis + temp + CONVERSION_OVERHEAD_US
    }

    /// Applies this config to a `REG_CONF1` word read from the device (read-modify-write).
    pub const fn apply_conf1(&self, current: u16) -> u16 {
        let mut v = current & !(CONF1_HALLCONF_MASK | CONF1_GAIN_MASK | CONF1_Z_SERIES | CONF1_BIST);
        v |= (self.hallconf as u16) & CONF1_HALLCONF_MASK;
        v |= ((self.gain_sel as u16) << CONF1_GAIN_SHIFT) & CONF1_GAIN_MASK;
        v
    }

    /// `REG_CONF2`: no burst, no WOC, no external trigger, **temperature compensation off**
    /// (keeps the signed X/Y/Z output format). `COMM_MODE` and reserved bits are preserved.
    pub const fn apply_conf2(&self, current: u16) -> u16 {
        current
            & !(CONF2_BURST_DATA_RATE_MASK
                | CONF2_BURST_SEL_MASK
                | CONF2_TCMP_EN
                | CONF2_EXT_TRG
                | CONF2_WOC_DIFF
                | CONF2_TRIG_INT_SEL)
    }

    /// `REG_CONF3`: `OSR`, `DIG_FILT`, `RES_X/Y/Z`, `OSR2`; reserved upper bits preserved.
    pub const fn apply_conf3(&self, current: u16) -> u16 {
        let r = (self.resolution & 0x03) as u16;
        let mut v = current & !CONF3_DEFINED_MASK;
        v |= (self.osr as u16) & CONF3_OSR_MASK;
        v |= ((self.dig_filt & 0x07) as u16) << CONF3_DIG_FILT_SHIFT;
        v |= r << CONF3_RES_X_SHIFT;
        v |= r << CONF3_RES_Y_SHIFT;
        v |= r << CONF3_RES_Z_SHIFT;
        v |= ((self.osr2 & 0x03) as u16) << CONF3_OSR2_SHIFT;
        v
    }
}

/// One T+X+Y+Z sample. X/Y/Z are normalised to signed LSB regardless of `RES`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MlxSample {
    pub x_lsb: i16,
    pub y_lsb: i16,
    pub z_lsb: i16,
    /// Raw `T` word (`T[°C] ≈ 35 + (raw - 46244) / 45.2`).
    pub temp_raw: u16,
    /// `true` if any axis hit its output-range limit for the configured `RES`.
    pub saturated: bool,
}

impl MlxSample {
    /// Squared Euclidean field magnitude in LSB² (no overflow: max ≈ 3.2e9 < u64).
    #[inline]
    pub fn magnitude_sq(&self) -> u64 {
        let x = self.x_lsb as i64;
        let y = self.y_lsb as i64;
        let z = self.z_lsb as i64;
        (x * x + y * y + z * z) as u64
    }

    /// Die temperature in 0.1 °C (integer-only).
    #[inline]
    pub const fn temp_deci_c(&self) -> i32 {
        350 + ((self.temp_raw as i32 - 46_244) * 100) / 452
    }
}

/// Non-generic error classification (for health counters / CAN flags).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MlxFault {
    /// Bus-level failure (NACK, arbitration loss, timeout).
    Bus,
    /// Device answered with the `ERROR` status bit set.
    StatusError,
    /// Device reported `RS` (reset) — must be re-initialised.
    UnexpectedReset,
    /// Status `D[1:0]` did not announce the expected payload length.
    LengthMismatch,
    /// Register read-back differs from what was written.
    VerifyMismatch,
    /// Configuration rejected before touching the bus.
    InvalidConfig,
}

/// Driver error carrying the underlying I²C error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MlxError<E> {
    I2c(E),
    Status(MlxStatus),
    UnexpectedReset(MlxStatus),
    LengthMismatch { expected: u8, status: MlxStatus },
    VerifyMismatch { reg: u8, wrote: u16, read: u16 },
    InvalidConfig,
}

impl<E> MlxError<E> {
    pub const fn fault(&self) -> MlxFault {
        match self {
            Self::I2c(_) => MlxFault::Bus,
            Self::Status(_) => MlxFault::StatusError,
            Self::UnexpectedReset(_) => MlxFault::UnexpectedReset,
            Self::LengthMismatch { .. } => MlxFault::LengthMismatch,
            Self::VerifyMismatch { .. } => MlxFault::VerifyMismatch,
            Self::InvalidConfig => MlxFault::InvalidConfig,
        }
    }
}

/// Normalises a raw axis word to signed LSB for the configured `RES` and flags saturation.
///
/// - `RES = 0, 1`: two's complement, full `i16` range.
/// - `RES = 2`: unsigned, zero-field = `32768`, valid span `±22000`.
/// - `RES = 3`: unsigned, zero-field = `16384`, valid span `±11000`.
pub const fn normalize_axis(raw: u16, resolution: u8) -> (i16, bool) {
    match resolution & 0x03 {
        0 | 1 => {
            let v = raw as i16;
            (v, v == i16::MAX || v == i16::MIN)
        }
        2 => {
            let v = raw as i32 - 32_768;
            (clamp_i16(v), v >= 22_000 || v <= -22_000)
        }
        _ => {
            let v = raw as i32 - 16_384;
            (clamp_i16(v), v >= 11_000 || v <= -11_000)
        }
    }
}

const fn clamp_i16(v: i32) -> i16 {
    if v > i16::MAX as i32 {
        i16::MAX
    } else if v < i16::MIN as i32 {
        i16::MIN
    } else {
        v as i16
    }
}

/// Parses a 9-byte `RM(TXYZ)` response (`status, T, X, Y, Z`).
pub fn parse_measurement<E>(buf: &[u8; 9], resolution: u8) -> Result<(MlxStatus, MlxSample), MlxError<E>> {
    let [st, t_h, t_l, x_h, x_l, y_h, y_l, z_h, z_l] = *buf;
    let status = MlxStatus(st);
    check_status(status)?;
    if status.data_bytes() != 8 {
        return Err(MlxError::LengthMismatch { expected: 8, status });
    }
    let (x, sx) = normalize_axis(u16::from_be_bytes([x_h, x_l]), resolution);
    let (y, sy) = normalize_axis(u16::from_be_bytes([y_h, y_l]), resolution);
    let (z, sz) = normalize_axis(u16::from_be_bytes([z_h, z_l]), resolution);
    Ok((
        status,
        MlxSample {
            x_lsb: x,
            y_lsb: y,
            z_lsb: z,
            temp_raw: u16::from_be_bytes([t_h, t_l]),
            saturated: sx || sy || sz,
        },
    ))
}

#[inline]
fn check_status<E>(status: MlxStatus) -> Result<(), MlxError<E>> {
    if status.reset_occurred() {
        Err(MlxError::UnexpectedReset(status))
    } else if status.error() {
        Err(MlxError::Status(status))
    } else {
        Ok(())
    }
}

/// Blocking MLX90393 driver. All bus waits are bounded by the HAL's I²C timeouts; the driver
/// itself never loops or sleeps — the caller schedules [`RESET_SETTLE_US`] and conversion time.
pub struct Mlx90393<I2C> {
    i2c: I2C,
    addr: u8,
    resolution: u8,
}

impl<I2C, E> Mlx90393<I2C>
where
    I2C: Write<Error = E> + WriteRead<Error = E>,
{
    pub const fn new(i2c: I2C, addr: u8) -> Self {
        Self { i2c, addr, resolution: Mlx90393Config::DEFAULT.resolution }
    }

    /// Returns the bus (e.g., to recover a wedged I²C peripheral).
    pub fn release(self) -> I2C {
        self.i2c
    }

    #[inline]
    pub const fn address(&self) -> u8 {
        self.addr
    }

    #[inline]
    pub fn set_address(&mut self, addr: u8) {
        self.addr = addr;
    }

    fn command(&mut self, cmd: u8) -> Result<MlxStatus, MlxError<E>> {
        let mut st = [0u8; 1];
        self.i2c.write_read(self.addr, &[cmd], &mut st).map_err(MlxError::I2c)?;
        Ok(MlxStatus(st[0]))
    }

    /// `EX`: leaves any burst/WOC mode. Status `RS` is tolerated here.
    pub fn exit_mode(&mut self) -> Result<MlxStatus, MlxError<E>> {
        self.command(CMD_EXIT)
    }

    /// `RT`: soft reset. Caller must wait [`RESET_SETTLE_US`] before the next command.
    pub fn reset(&mut self) -> Result<MlxStatus, MlxError<E>> {
        self.command(CMD_RESET)
    }

    /// `RR`: reads one volatile register.
    pub fn read_register(&mut self, reg: u8) -> Result<u16, MlxError<E>> {
        let mut buf = [0u8; 3];
        self.i2c
            .write_read(self.addr, &[CMD_READ_REGISTER, reg << 2], &mut buf)
            .map_err(MlxError::I2c)?;
        let [st, hi, lo] = buf;
        let status = MlxStatus(st);
        if status.error() {
            return Err(MlxError::Status(status));
        }
        Ok(u16::from_be_bytes([hi, lo]))
    }

    /// `WR`: writes one volatile register (never `HS` — NVRAM is left untouched).
    pub fn write_register(&mut self, reg: u8, value: u16) -> Result<(), MlxError<E>> {
        let [hi, lo] = value.to_be_bytes();
        let mut st = [0u8; 1];
        self.i2c
            .write_read(self.addr, &[CMD_WRITE_REGISTER, hi, lo, reg << 2], &mut st)
            .map_err(MlxError::I2c)?;
        let status = MlxStatus(st[0]);
        if status.error() {
            return Err(MlxError::Status(status));
        }
        Ok(())
    }

    fn rmw_verify(&mut self, reg: u8, f: impl Fn(u16) -> u16) -> Result<(), MlxError<E>> {
        let current = self.read_register(reg)?;
        let wanted = f(current);
        if wanted != current {
            self.write_register(reg, wanted)?;
        }
        let read = self.read_register(reg)?;
        if read != wanted {
            return Err(MlxError::VerifyMismatch { reg, wrote: wanted, read });
        }
        Ok(())
    }

    /// Programs `CONF1..CONF3` (read-modify-write + read-back verify). Call after
    /// [`Self::exit_mode`] / [`Self::reset`] + settle.
    pub fn configure(&mut self, cfg: &Mlx90393Config) -> Result<(), MlxError<E>> {
        if !cfg.is_valid() {
            return Err(MlxError::InvalidConfig);
        }
        self.rmw_verify(REG_CONF1, |v| cfg.apply_conf1(v))?;
        self.rmw_verify(REG_CONF2, |v| cfg.apply_conf2(v))?;
        self.rmw_verify(REG_CONF3, |v| cfg.apply_conf3(v))?;
        self.resolution = cfg.resolution & 0x03;
        Ok(())
    }

    /// `SM(TXYZ)`: starts one single conversion.
    pub fn start_single(&mut self) -> Result<MlxStatus, MlxError<E>> {
        let status = self.command(CMD_START_SINGLE | AXES_TXYZ)?;
        check_status(status)?;
        Ok(status)
    }

    /// `RM(TXYZ)`: reads the conversion started by the previous [`Self::start_single`].
    pub fn read_measurement(&mut self) -> Result<MlxSample, MlxError<E>> {
        let mut buf = [0u8; 9];
        self.i2c
            .write_read(self.addr, &[CMD_READ_MEASUREMENT | AXES_TXYZ], &mut buf)
            .map_err(MlxError::I2c)?;
        parse_measurement(&buf, self.resolution).map(|(_, s)| s)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::indexing_slicing, clippy::panic)]
mod tests {
    use super::*;

    /// Scripted I²C mock: records writes, replays queued responses.
    struct MockI2c {
        regs: [u16; 3],
        pending_meas: Option<[u8; 8]>,
        next_status: u8,
        log: [u8; 64],
        log_len: usize,
        fail_next: bool,
    }

    impl MockI2c {
        fn new() -> Self {
            Self { regs: [0x007C, 0x6000, 0xE000], pending_meas: None, next_status: 0x00, log: [0; 64], log_len: 0, fail_next: false }
        }
        fn push_log(&mut self, b: u8) {
            if self.log_len < self.log.len() {
                self.log[self.log_len] = b;
                self.log_len += 1;
            }
        }
    }

    impl Write for MockI2c {
        type Error = ();
        fn write(&mut self, _addr: u8, bytes: &[u8]) -> Result<(), ()> {
            for &b in bytes {
                self.push_log(b);
            }
            Ok(())
        }
    }

    impl WriteRead for MockI2c {
        type Error = ();
        fn write_read(&mut self, addr: u8, bytes: &[u8], buf: &mut [u8]) -> Result<(), ()> {
            assert_eq!(addr, MLX90393_DEFAULT_ADDR);
            if self.fail_next {
                self.fail_next = false;
                return Err(());
            }
            self.push_log(bytes[0]);
            let st = self.next_status;
            match bytes[0] & 0xF0 {
                CMD_READ_REGISTER => {
                    let v = self.regs[(bytes[1] >> 2) as usize];
                    buf[0] = st;
                    buf[1..3].copy_from_slice(&v.to_be_bytes());
                }
                CMD_WRITE_REGISTER => {
                    self.regs[(bytes[3] >> 2) as usize] = u16::from_be_bytes([bytes[1], bytes[2]]);
                    buf[0] = st;
                }
                CMD_START_SINGLE => {
                    self.pending_meas = Some([0xB4, 0xA4, 0x01, 0x00, 0xFF, 0x00, 0x80, 0x00]);
                    buf[0] = st | 0x20;
                }
                CMD_READ_MEASUREMENT => match self.pending_meas.take() {
                    Some(m) => {
                        buf[0] = st | 0x03;
                        buf[1..9].copy_from_slice(&m);
                    }
                    None => {
                        buf[0] = st | 0x10;
                    }
                },
                _ => buf[0] = st,
            }
            Ok(())
        }
    }

    #[test]
    fn status_bits_decode() {
        let s = MlxStatus(0b0011_0111);
        assert!(s.single_mode() && s.error() && s.reset_occurred());
        assert!(!s.burst_mode() && !s.woc_mode() && !s.single_error_detected());
        assert_eq!(s.data_bytes(), 8);
        assert_eq!(MlxStatus(0x00).data_bytes(), 2);
    }

    #[test]
    fn conversion_time_matches_datasheet_formula() {
        let cfg = Mlx90393Config::DEFAULT; // OSR=1, DIG_FILT=2, OSR2=0
        assert_eq!(cfg.conversion_time_us(), 3 * (67 + 128 * 6) + (67 + 192) + CONVERSION_OVERHEAD_US);
        let slow = Mlx90393Config { osr: 3, dig_filt: 7, osr2: 3, ..cfg };
        assert!(slow.conversion_time_us() > 100_000);
    }

    #[test]
    fn invalid_osr_filter_combinations_rejected() {
        let base = Mlx90393Config::DEFAULT;
        assert!(base.is_valid());
        assert!(!Mlx90393Config { osr: 0, dig_filt: 1, ..base }.is_valid());
        assert!(!Mlx90393Config { osr: 1, dig_filt: 0, ..base }.is_valid());
        assert!(Mlx90393Config { osr: 0, dig_filt: 2, ..base }.is_valid());
        assert!(!Mlx90393Config { gain_sel: 8, ..base }.is_valid());
        assert!(!Mlx90393Config { hallconf: 0x05, ..base }.is_valid());
    }

    #[test]
    fn register_rmw_fields() {
        let cfg = Mlx90393Config { gain_sel: 5, hallconf: 0x0C, resolution: 2, osr: 3, osr2: 1, dig_filt: 6 };
        assert_eq!(cfg.apply_conf1(0xFF00), 0xFE00 | 0x005C);
        assert_eq!(cfg.apply_conf2(0xFFFF), 0x6000);
        let c3 = cfg.apply_conf3(0xE000);
        assert_eq!(c3 & 0x3, 3);
        assert_eq!((c3 >> 2) & 0x7, 6);
        assert_eq!((c3 >> 5) & 0x3, 2);
        assert_eq!((c3 >> 7) & 0x3, 2);
        assert_eq!((c3 >> 9) & 0x3, 2);
        assert_eq!((c3 >> 11) & 0x3, 1);
        assert_eq!(c3 & 0xE000, 0xE000);
    }

    #[test]
    fn normalize_axis_per_resolution() {
        assert_eq!(normalize_axis(0xFFFF, 0), (-1, false));
        assert_eq!(normalize_axis(0x7FFF, 1), (i16::MAX, true));
        assert_eq!(normalize_axis(32_768 + 100, 2), (100, false));
        assert_eq!(normalize_axis(32_768 - 22_000, 2), (-22_000, true));
        assert_eq!(normalize_axis(16_384 - 5, 3), (-5, false));
        assert_eq!(normalize_axis(16_384 + 11_000, 3), (11_000, true));
    }

    #[test]
    fn parse_rejects_error_reset_and_length() {
        let ok = [0x03, 0xB4, 0xA4, 0x01, 0x00, 0xFF, 0x00, 0x80, 0x00];
        let (_, s) = parse_measurement::<()>(&ok, 0).unwrap();
        assert_eq!((s.temp_raw, s.x_lsb, s.y_lsb, s.z_lsb), (0xB4A4, 256, -256, i16::MIN));
        assert!(s.saturated);
        assert!(matches!(parse_measurement::<()>(&[0x13, 0, 0, 0, 0, 0, 0, 0, 0], 0), Err(MlxError::Status(_))));
        assert!(matches!(parse_measurement::<()>(&[0x07, 0, 0, 0, 0, 0, 0, 0, 0], 0), Err(MlxError::UnexpectedReset(_))));
        assert!(matches!(parse_measurement::<()>(&[0x01, 0, 0, 0, 0, 0, 0, 0, 0], 0), Err(MlxError::LengthMismatch { .. })));
    }

    #[test]
    fn driver_configure_then_pipelined_measure() {
        let mut dev = Mlx90393::new(MockI2c::new(), MLX90393_DEFAULT_ADDR);
        dev.exit_mode().unwrap();
        dev.reset().unwrap();
        let cfg = Mlx90393Config { resolution: 0, ..Mlx90393Config::DEFAULT };
        dev.configure(&cfg).unwrap();
        // RM before any SM -> device ERROR.
        assert_eq!(dev.read_measurement().unwrap_err().fault(), MlxFault::StatusError);
        dev.start_single().unwrap();
        let s = dev.read_measurement().unwrap();
        assert_eq!(s.x_lsb, 256);
        let i2c = dev.release();
        assert_eq!(i2c.regs[2] & 0x1FFF, cfg.apply_conf3(0xE000) & 0x1FFF);
    }

    #[test]
    fn driver_surfaces_bus_errors() {
        let mut i2c = MockI2c::new();
        i2c.fail_next = true;
        let mut dev = Mlx90393::new(i2c, MLX90393_DEFAULT_ADDR);
        assert_eq!(dev.start_single().unwrap_err().fault(), MlxFault::Bus);
        assert_eq!(dev.configure(&Mlx90393Config { osr: 0, dig_filt: 0, ..Mlx90393Config::DEFAULT }).unwrap_err().fault(), MlxFault::InvalidConfig);
    }

    #[test]
    fn address_scanner_wraps_factory_range() {
        assert_eq!(next_mlx90393_addr(0x0C), 0x0D);
        assert_eq!(next_mlx90393_addr(0x1A), 0x1B);
        assert_eq!(next_mlx90393_addr(0x1B), 0x0C);
        assert_eq!(next_mlx90393_addr(0x00), 0x0C);
    }
}
