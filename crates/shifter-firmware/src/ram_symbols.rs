//! RustTooner-visible DWARF RAM symbols and their single-purpose safe accessors.
//!
//! | Symbol | Type | Writer | Purpose |
//! |---|---|---|---|
//! | `WORKING_CAL_RAM` | [`ShifterCal`] (92 B) | `sense_100hz` + SWD | Live calibration Working Page (`push_live_ram` / field pokes) |
//! | `RTM_LIVE_RAM` | `RtmLiveSnapshot<3>` | `rtm_supervisor` (TIM4) | CPU load, task timing, stack, reset reason |
//! | `SHIFTER_LIVE_RAM` | [`ShifterLiveRam`] | `sense_100hz` | Raw X/Y/Z/T + gear for gate calibration |
//! | `CAL_COMMIT_REQUEST` | `AtomicU32` | SWD | Write [`CAL_COMMIT_MAGIC`] to burn the active cal into Page 63 |
//! | `CAL_COMMIT_STATUS` | `AtomicU32` | firmware | [`commit_status`] result code |

use core::ptr::{addr_of, addr_of_mut};
use core::sync::atomic::{AtomicU32, Ordering};

use ecu_rtm_cm::RtmLiveSnapshot;
use shifter_core::{ShifterCal, ShifterLiveRam};

pub use shifter_core::RTM_TASKS;

// Zero-Flash `.rust_tooner (INFO)` manifest section emitted by `ecu-tooner-gen` in `build.rs`.
include!(concat!(env!("OUT_DIR"), "/tooner_section.rs"));

/// `"CMIT"` — request a standstill Page 63 commit of the active calibration.
pub const CAL_COMMIT_MAGIC: u32 = 0x5449_4D43;

/// Values reported in `CAL_COMMIT_STATUS`.
pub mod commit_status {
    pub const IDLE: u32 = 0;
    pub const IN_PROGRESS: u32 = 1;
    pub const OK: u32 = 2;
    /// Refused: lever not locked in Neutral while a valid Flash calibration is in service.
    pub const REJECTED_NOT_NEUTRAL: u32 = 3;
    pub const BUSY: u32 = 4;
    pub const FLASH_ERROR: u32 = 5;
    pub const VERIFY_FAILED: u32 = 6;
    pub const OUT_OF_BOUNDS: u32 = 7;
}

#[no_mangle]
#[used]
static mut WORKING_CAL_RAM: ShifterCal = ShifterCal::DEFAULT;

#[no_mangle]
#[used]
static mut RTM_LIVE_RAM: RtmLiveSnapshot<RTM_TASKS> = RtmLiveSnapshot::zeroed();

#[no_mangle]
#[used]
static mut SHIFTER_LIVE_RAM: ShifterLiveRam = ShifterLiveRam::ZEROED;

#[no_mangle]
#[used]
pub static CAL_COMMIT_REQUEST: AtomicU32 = AtomicU32::new(0);

#[no_mangle]
#[used]
pub static CAL_COMMIT_STATUS: AtomicU32 = AtomicU32::new(commit_status::IDLE);

/// Writes `cal` into `WORKING_CAL_RAM`.
///
/// Must only be called from `#[init]` or the `sense_100hz` task (the single firmware writer).
pub fn store_working_cal(cal: &ShifterCal) {
    // SAFETY:
    // 1. Soundness: `WORKING_CAL_RAM` is a valid, aligned `'static` `ShifterCal`; accessed only
    //    through raw pointers (no `&`/`&mut` references to the `static mut` are formed).
    // 2. Necessity: the symbol must be a plain mutable static so SWD can poke it by DWARF address.
    // 3. Concurrency: single firmware writer (init / sense_100hz at one RTIC priority); the only
    //    other writer is the external debugger, whose torn writes are re-validated by
    //    `ShifterCal::from_bytes` (CRC recomputed + bounds) before use.
    // 4. Fail-safe: RAM-only; the classifier keeps the last validated calibration.
    unsafe { ecu_rtm_cm::cal_ram::write_working_cal_ram(addr_of_mut!(WORKING_CAL_RAM), cal) }
}

/// Returns a validated calibration if SWD changed `WORKING_CAL_RAM` relative to `current`.
///
/// Must only be called from the `sense_100hz` task.
pub fn poll_working_cal(current: &ShifterCal) -> Option<ShifterCal> {
    // SAFETY:
    // 1. Soundness: volatile byte reads of a valid `'static` `ShifterCal` via raw pointer.
    // 2. Necessity: detects out-of-band debugger writes the compiler cannot see.
    // 3. Concurrency: same single-task discipline as `store_working_cal`.
    // 4. Fail-safe: invalid/torn images fail CRC/bounds validation and are ignored.
    unsafe { ecu_rtm_cm::cal_ram::poll_working_cal_ram_if_changed(addr_of!(WORKING_CAL_RAM), current) }
}

/// Publishes the RTM snapshot. Must only be called from the `rtm_supervisor` task.
pub fn store_rtm_live(snap: &RtmLiveSnapshot<RTM_TASKS>) {
    // SAFETY:
    // 1. Soundness: volatile whole-struct write through a raw pointer to a valid `'static`.
    // 2. Necessity: plain `static mut` keeps a flat DWARF layout for RustTooner.
    // 3. Concurrency: single writer (TIM4 supervisor task); firmware never reads it back.
    // 4. Fail-safe: diagnostic RAM only.
    unsafe { core::ptr::write_volatile(addr_of_mut!(RTM_LIVE_RAM), *snap) }
}

/// Publishes the shifter live snapshot. Must only be called from the `sense_100hz` task.
pub fn store_shifter_live(live: &ShifterLiveRam) {
    // SAFETY:
    // 1. Soundness: volatile whole-struct write through a raw pointer to a valid `'static`.
    // 2. Necessity: plain `static mut` keeps a flat DWARF layout for RustTooner.
    // 3. Concurrency: single writer (sense_100hz); firmware never reads it back.
    // 4. Fail-safe: diagnostic RAM only.
    unsafe { core::ptr::write_volatile(addr_of_mut!(SHIFTER_LIVE_RAM), *live) }
}

/// Atomically consumes a pending SWD commit request.
pub fn take_commit_request() -> bool {
    CAL_COMMIT_REQUEST
        .compare_exchange(CAL_COMMIT_MAGIC, 0, Ordering::AcqRel, Ordering::Relaxed)
        .is_ok()
}

pub fn set_commit_status(status: u32) {
    CAL_COMMIT_STATUS.store(status, Ordering::Release);
}
