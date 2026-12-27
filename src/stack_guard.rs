//! Stack high-water marks, hardware stack limits, and fault-to-reset.
//!
//! Both stacks are small and Core 1's (in the SRAM8/9 bank) sits directly above
//! Core 0's, so an unchecked Core 1 overflow would corrupt Core 0's stack.
//!
//! * Each stack is painted at start and [`core0_usage`] / [`core1_usage`]
//!   report the deepest point reached (`AT+MEM?`).
//! * `MSPLIM` is set on both cores, so an overflow faults at the boundary
//!   instead of overwriting the neighbour.
//! * Any HardFault (including a panic, which ends in `udf`) records the core
//!   and fault status in watchdog scratch registers and resets the chip, so
//!   an unattended receiver comes back instead of hanging. The record is
//!   reported once after the reset ([`take_last_fault`]).

use core::sync::atomic::{AtomicU32, Ordering};

/// Fill pattern for unused stack words.
const PAINT: usize = 0x5AC5_5AC5;

extern "C" {
    static _stack_start: u32;
    static _stack_end: u32;
}

#[cfg(feature = "bps-track")]
static C1_LO: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "bps-track")]
static C1_WORDS: AtomicU32 = AtomicU32::new(0);

// Watchdog scratch 2/3 survive the watchdog reset. Scratch 0 is the
// sysclk-300 boot guard; 4-7 are read by the boot ROM.
const WDOG: usize = 0x400d_8000;
const WDOG_CTRL: *mut u32 = WDOG as *mut u32;
const WDOG_SCRATCH2: *mut u32 = (WDOG + 0x14) as *mut u32;
const WDOG_SCRATCH3: *mut u32 = (WDOG + 0x18) as *mut u32;
const WDOG_TRIGGER: u32 = 1 << 31;
const FAULT_MAGIC: u32 = 0xFA17_0000;
/// SIO CPUID: 0 on Core 0, 1 on Core 1.
const SIO_CPUID: *const u32 = 0xd000_0000 as *const u32;
/// Configurable / HardFault status registers.
const SCB_CFSR: *const u32 = 0xE000_ED28 as *const u32;
const SCB_HFSR: *const u32 = 0xE000_ED2C as *const u32;

#[inline(always)]
fn sp() -> usize {
    let s: usize;
    unsafe { core::arch::asm!("mov {}, sp", out(reg) s, options(nomem, nostack)) };
    s
}

#[inline(always)]
unsafe fn set_msplim(v: u32) {
    core::arch::asm!("msr MSPLIM, {}", in(reg) v, options(nomem, nostack));
}

/// Paint `words` words from `lo` upward.
pub fn paint(lo: *mut usize, words: usize) {
    for i in 0..words {
        unsafe { core::ptr::write_volatile(lo.add(i), PAINT) };
    }
}

/// Bytes of a painted stack that have been touched: everything above the
/// lowest word that no longer holds the pattern.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn used_bytes(lo: usize, hi: usize) -> usize {
    let mut a = lo;
    while a < hi && unsafe { core::ptr::read_volatile(a as *const usize) } == PAINT {
        a += 4;
    }
    hi - a
}

/// Core 0, first thing in `main`: paint the free stack below this frame and
/// set the stack limit to the bottom of the region.
#[inline(never)]
pub fn init_core0() {
    let lo = core::ptr::addr_of!(_stack_end) as usize;
    let top = sp().saturating_sub(128);
    if top > lo {
        paint(lo as *mut usize, (top - lo) / 4);
    }
    unsafe { set_msplim(lo as u32) };
}

/// Record Core 1's stack (already painted) for [`core1_usage`] and
/// [`core1_enter`].
#[cfg(feature = "bps-track")]
pub fn set_core1_stack(lo: *mut usize, words: usize) {
    C1_LO.store(lo as u32, Ordering::Release);
    C1_WORDS.store(words as u32, Ordering::Release);
}

/// Core 1, first thing on entry: stack limit at the bottom of its stack.
#[cfg(feature = "bps-track")]
pub fn core1_enter() {
    let lo = C1_LO.load(Ordering::Acquire);
    if lo != 0 {
        unsafe { set_msplim(lo) };
    }
}

/// `(used, size)` bytes of Core 0's stack.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
pub fn core0_usage() -> (usize, usize) {
    let lo = core::ptr::addr_of!(_stack_end) as usize;
    let hi = core::ptr::addr_of!(_stack_start) as usize;
    (used_bytes(lo, hi), hi - lo)
}

/// `(used, size)` bytes of Core 1's stack. `(0, 0)` before spawn.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
pub fn core1_usage() -> (usize, usize) {
    let lo = C1_LO.load(Ordering::Acquire) as usize;
    let size = C1_WORDS.load(Ordering::Acquire) as usize * 4;
    if lo == 0 {
        return (0, 0);
    }
    (used_bytes(lo, lo + size), size)
}

/// Fault left by the previous run: `(core, CFSR, HFSR-high-byte)`. Reads
/// and clears the record, so call once at boot.
pub fn take_last_fault() -> Option<(u8, u32, u8)> {
    let tag = unsafe { core::ptr::read_volatile(WDOG_SCRATCH2) };
    if tag & 0xFFFF_0000 != FAULT_MAGIC {
        return None;
    }
    let cfsr = unsafe { core::ptr::read_volatile(WDOG_SCRATCH3) };
    unsafe {
        core::ptr::write_volatile(WDOG_SCRATCH2, 0);
        core::ptr::write_volatile(WDOG_SCRATCH3, 0);
    }
    Some(((tag >> 8) as u8 & 1, cfsr, tag as u8))
}

static LAST_FAULT: AtomicU32 = AtomicU32::new(0);
static LAST_FAULT_CFSR: AtomicU32 = AtomicU32::new(0);

/// Keep the boot-time fault record for `AT+MEM?`.
pub fn remember_fault(f: Option<(u8, u32, u8)>) {
    if let Some((core, cfsr, hfsr)) = f {
        LAST_FAULT.store(FAULT_MAGIC | ((core as u32) << 8) | hfsr as u32, Ordering::Relaxed);
        LAST_FAULT_CFSR.store(cfsr, Ordering::Relaxed);
    }
}

/// The fault recorded before this boot, if any: `(core, CFSR, HFSR byte)`.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
pub fn last_fault() -> Option<(u8, u32, u8)> {
    let t = LAST_FAULT.load(Ordering::Relaxed);
    if t == 0 {
        return None;
    }
    Some(((t >> 8) as u8 & 1, LAST_FAULT_CFSR.load(Ordering::Relaxed), t as u8))
}

/// HardFault vector. Clears the stack limit before anything is pushed: after
/// a stack-limit fault SP sits at the limit and the first push would fault
/// again (lockup).
#[unsafe(naked)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn HardFault() -> ! {
    core::arch::naked_asm!(
        "movs r0, #0",
        "msr MSPLIM, r0",
        "b {h}",
        h = sym fault_reset,
    )
}

/// Record which core faulted and why, then reset the chip by watchdog.
extern "C" fn fault_reset() -> ! {
    unsafe {
        let core = core::ptr::read_volatile(SIO_CPUID) & 1;
        let cfsr = core::ptr::read_volatile(SCB_CFSR);
        let hfsr = core::ptr::read_volatile(SCB_HFSR) >> 24;
        core::ptr::write_volatile(WDOG_SCRATCH3, cfsr);
        core::ptr::write_volatile(WDOG_SCRATCH2, FAULT_MAGIC | (core << 8) | (hfsr & 0xff));
        core::ptr::write_volatile(WDOG_CTRL, core::ptr::read_volatile(WDOG_CTRL) | WDOG_TRIGGER);
    }
    loop {
        cortex_m::asm::nop();
    }
}
