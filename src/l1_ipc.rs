//! Dual-core L1 mailbox: Core 0 captures + tracks; Core 1 decodes.
//!
//! Protocol (one-deep):
//!   Idle → Core0 fills [`CAP_L1`], [`submit`] → JobReady
//!        → Core1 [`core1_main`] → Busy → ResultReady
//!        → Core0 [`try_take_result`] → Idle
//!
//! Memory: CAP_L1 must hold the LDPC arena for rate 6/15 (~92k u32) which is
//! larger than a single 32K capture workspace; track uses a separate buffer.

use core::sync::atomic::{compiler_fence, AtomicU8, Ordering};

use crate::l1dec::{self, L1Result};
use crate::timebase::Time96;

/// Long capture, then the OFDM and LDPC workspace. The OFDM stage sets the
/// size: a 32K FFT body is 65_536 words, and after it sit the channel
/// estimate scratch (an 8192-point grid plus pilots, ~20.7k words at dx=12)
/// or the subsequent-preamble tables (up to ~25k words at dx=3). The capture
/// itself needs ~55k and the 16-bit LDPC workspace ~56k.
pub const L1_CAP_WORDS: usize = 92_160;

const ST_IDLE: u8 = 0;
const ST_JOB_READY: u8 = 1;
const ST_BUSY: u8 = 2;
pub(crate) const ST_RESULT_READY: u8 = 3;

/// Job description; samples live in [`CAP_L1`].
#[derive(Clone, Copy)]
pub struct L1Job {
    pub id: u32,
    pub p0_idx: usize,
    /// Symbol-0 Part-C / CP start (board-rate index) used for L1D_time stamp.
    pub peak_idx: usize,
    /// `f32::to_bits`; `f32::NAN` bits ⇒ no prior.
    pub prior_cfo_bits: u32,
    /// Bootstrap stamp frozen at capture (pair with TAI on result).
    pub t_p0: Time96,
    /// Optional known preamble_structure (0..159). `0xFF` ⇒ decode from bootstrap signaling.
    pub ps_hint: u8,
    /// Tuned RF center (Hz) — CFO search span = ppm·rf (capped at 10 kHz).
    pub rf_hz: u32,
}

static STATE: AtomicU8 = AtomicU8::new(ST_IDLE);
static mut JOB: L1Job = L1Job {
    id: 0,
    p0_idx: 0,
    peak_idx: 0,
    prior_cfo_bits: 0,
    t_p0: Time96::ZERO,
    ps_hint: 0xFF,
    rf_hz: crate::board::DEFAULT_CENTER_HZ,
};
static mut RESULT: L1Result = L1Result::EMPTY;
static mut RESULT_ID: u32 = 0;
static mut RESULT_T_P0: Time96 = Time96::ZERO;
static mut RESULT_PEAK: usize = 0;

/// L1 capture + decode workspace. Only touch when [`is_idle`] (Core0) or Busy (Core1).
static mut CAP_L1: [u32; L1_CAP_WORDS] = [0; L1_CAP_WORDS];

#[inline]
pub fn is_idle() -> bool {
    STATE.load(Ordering::Acquire) == ST_IDLE
}

/// Exclusive access to CAP_L1 for Core0 fill — only when idle.
pub fn cap_l1_mut() -> Option<&'static mut [u32]> {
    if is_idle() {
        Some(unsafe { &mut *core::ptr::addr_of_mut!(CAP_L1) })
    } else {
        None
    }
}

/// Publish a job after Core0 has filled CAP_L1. Returns false if not idle.
pub fn submit(job: L1Job) -> bool {
    if !is_idle() {
        return false;
    }
    unsafe {
        JOB = job;
    }
    compiler_fence(Ordering::Release);
    STATE.store(ST_JOB_READY, Ordering::Release);
    true
}

/// Address of the mailbox state byte, for a RAM-resident poll loop.
pub(crate) fn state_ptr() -> *const u8 {
    STATE.as_ptr()
}

/// Poll completed decode. Transitions ResultReady → Idle.
/// Returns `(job_id, result, t_p0_stamp, peak_idx)`.
pub fn try_take_result() -> Option<(u32, L1Result, Time96, usize)> {
    if STATE.load(Ordering::Acquire) != ST_RESULT_READY {
        return None;
    }
    compiler_fence(Ordering::Acquire);
    let out = unsafe { (RESULT_ID, RESULT, RESULT_T_P0, RESULT_PEAK) };
    STATE.store(ST_IDLE, Ordering::Release);
    Some(out)
}

fn prior_from_bits(bits: u32) -> Option<f32> {
    let f = f32::from_bits(bits);
    if f.is_nan() {
        None
    } else {
        Some(f)
    }
}

pub fn prior_cfo_bits(cfo: Option<f32>) -> u32 {
    cfo.unwrap_or(f32::NAN).to_bits()
}

/// Core 1 entry for [`Multicore::spawn`] (`FnOnce()` — loops forever).
pub fn core1_main() {
    // No IRQ handlers on this core. The decode frame already fills most of
    // the SRAM8/9 stack; an interrupt entry would walk off the end.
    cortex_m::interrupt::disable();
    crate::stack_guard::core1_enter();
    crate::timebase::enable_cyccnt_this_core();
    loop {
        if STATE.load(Ordering::Acquire) == ST_JOB_READY {
            STATE.store(ST_BUSY, Ordering::Release);
            compiler_fence(Ordering::Acquire);
            let job = unsafe { JOB };
            let prior = prior_from_bits(job.prior_cfo_bits);
            let words = unsafe { &mut CAP_L1[..] };
            let ps_hint = if job.ps_hint < 160 {
                Some(job.ps_hint)
            } else {
                None
            };
            let res = l1dec::decode_from_capture(words, job.p0_idx, prior, ps_hint, job.rf_hz);
            unsafe {
                RESULT = res;
                RESULT_T_P0 = job.t_p0;
                RESULT_PEAK = job.peak_idx;
                RESULT_ID = job.id;
            }
            compiler_fence(Ordering::Release);
            STATE.store(ST_RESULT_READY, Ordering::Release);
        }
        cortex_m::asm::nop();
        cortex_m::asm::nop();
        cortex_m::asm::nop();
        cortex_m::asm::nop();
    }
}
