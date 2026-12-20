//! Board-level fail-safe helpers (the only place raw register `unsafe` lives besides the
//! RustTooner RAM symbols in [`crate::ram_symbols`]).
//!
//! Safe state for this node = **bus-silent**: abort pending bxCAN mailboxes and request CAN
//! init mode so no stale gear frame can be sent. The H723 then sees a `0x620` timeout and
//! treats the gear as unknown; the IWDG (started in `#[init]`) resets the node.

use core::panic::PanicInfo;

use cortex_m_rt::{exception, ExceptionFrame};
use stm32f1xx_hal::pac;

/// Aborts all three TX mailboxes and forces `CAN1` into initialization mode (bus-silent).
#[inline]
pub fn force_can_silent() {
    // SAFETY:
    // 1. Soundness: single 32-bit writes to CAN1 TSR (write-1 ABRQx bits) and an MCR RMW;
    //    no Rust references to CAN1 memory are created or aliased.
    // 2. Necessity: called from panic/HardFault where the RTIC-owned `bxcan::Tx` is unreachable.
    // 3. Concurrency: callers disable interrupts first; nothing can preempt and touch CAN1.
    // 4. Fail-safe: CAN1 stops transmitting; H723 sees a reception timeout (gear unknown).
    unsafe {
        let can = &*pac::CAN1::ptr();
        can.tsr.write(|w| w.abrq0().set_bit().abrq1().set_bit().abrq2().set_bit());
        can.mcr.modify(|_, w| w.inrq().set_bit());
    }
}

/// Drives the Blue Pill PC13 LED (active-low) ON via `GPIOC.BSRR` (atomic, no RMW).
#[inline]
fn led_on_raw() {
    // SAFETY:
    // 1. Soundness: BSRR is a write-only set/reset register; writing BR13 only affects PC13.
    // 2. Necessity: HAL pin object is owned by an RTIC task and unreachable from fault context.
    // 3. Concurrency: atomic hardware set/reset, called with interrupts disabled.
    // 4. Fail-safe: only the status LED changes.
    unsafe {
        (*pac::GPIOC::ptr()).bsrr.write(|w| w.br13().set_bit());
    }
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    force_can_silent();
    led_on_raw();
    defmt::error!("PANIC: {}", defmt::Display2Format(info));
    // Wait for the IWDG (if started) to reset the node; otherwise stay bus-silent.
    loop {
        cortex_m::asm::nop();
    }
}

/// # Safety
/// Hardware `HardFault` exception vector invoked by Cortex-M3 on fault; `ef` points to the
/// stacked exception frame pushed by hardware.
#[exception]
unsafe fn HardFault(ef: &ExceptionFrame) -> ! {
    cortex_m::interrupt::disable();
    force_can_silent();
    led_on_raw();
    defmt::error!("HardFault pc={=u32:#010x} lr={=u32:#010x}", ef.pc(), ef.lr());
    loop {
        cortex_m::asm::nop();
    }
}
