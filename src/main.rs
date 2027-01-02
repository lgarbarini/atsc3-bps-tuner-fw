//! BPSTuner bring-up firmware.
//!
//! Runs the four bring-up stages from the task brief, in order, logging every
//! step over defmt/RTT (`probe-rs run`) and signalling status on the two LEDs:
//!
//!   Stage 1  Si2141 register access  — POWER_UP + GET_REV/PART_INFO   → LED1
//!   Stage 2  tune default RF         — ATSC low-IF properties + tune
//!   Stage 3  AD9283 capture          — PIO 25 MHz clock + DMA, stats   → LED2
//!   Stage 4  bootstrap detect        — Fs/4 mix → ÷4 → CP-correlation  → both
//!
//! LED key (D2=GPIO25 status, D3=GPIO24 ADC / PPS mirror):
//!   * boot: both off
//!   * D2 solid  → tuner responds on I²C
//!   * D3 solid  → ADC bus is toggling (alive)
//!   * D3 blink  → detect loop running (one blink per capture window)
//!   * both blink fast → bootstrap detected
//!   * both alternate forever → a stage failed (also see the defmt error)

#![no_std]
#![no_main]

use defmt::*;
use defmt_rtt as _;
use panic_probe as _;

use cortex_m::delay::Delay;
use embedded_hal::digital::{ErrorType, OutputPin};
use embedded_hal::i2c::I2c;
use fugit::RateExtU32;
#[cfg(not(feature = "bps-track"))]
use num_complex::Complex32;
use rp235x_hal as hal;

use hal::clocks::{Clock, ClocksManager};
use hal::dma::DMAExt;
#[cfg(feature = "bps-track")]
use hal::gpio::FunctionPio1;
use hal::gpio::{FunctionI2c, FunctionPio0, OutputDriveStrength, OutputSlewRate, PullUp};
#[cfg(feature = "bps-track")]
use hal::multicore::{Multicore, StackAllocation};
use hal::pio::PIOExt;
use hal::pll::{PLLConfig, PhaseLockedLoop, PhaseLockedLoopDevice};
use hal::Sio;

mod adc_pio;
#[cfg(feature = "usb-cdc")]
mod at_cmd;
mod board;
mod detect;
#[cfg(feature = "bps-track")]
mod dpll;
#[cfg(feature = "bps-track")]
mod l1_ipc;
#[cfg(feature = "bps-track")]
mod l1dec;
#[cfg(all(feature = "bps-track", feature = "psram-tables"))]
mod psram;

/// Keeps `.flash_tables` in the link when this feature is on but `bps-track`
/// (the real tables) is not. Not linked into the tracker image.
#[cfg(all(feature = "psram-tables", not(feature = "bps-track")))]
#[link_section = ".flash_tables"]
#[used]
static PSRAM_TABLES_LINK_ANCHOR: u32 = 0;
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
mod pps_diff;
#[cfg(feature = "bps-track")]
mod pps_pio;
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
mod plp_log;
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
mod plp_cap;
mod si2141;
mod stack_guard;
#[cfg(feature = "bps-track")]
mod timebase;
#[cfg(feature = "usb-cdc")]
mod usb_io;

/// Core 1 stack for L1 decode (iterative LDPC, no deep recursion).
/// Placed in banked SRAM8/9 so striped RAM stays free for CAP_L1, USB, and
/// Core 0's stack. With `psram-tables` the bottom 2816 bytes of that bank
/// hold the BP loop and the RAM timing helpers, so this stack is 1312 words
/// (5248 bytes) instead of 6 KiB.
#[cfg(all(feature = "bps-track", feature = "psram-tables"))]
const CORE1_STACK_WORDS: usize = 1312;
#[cfg(all(feature = "bps-track", not(feature = "psram-tables")))]
const CORE1_STACK_WORDS: usize = 1536;

/// `.sram89` is NOLOAD and **not** zeroed by cortex-m-rt; [`core1_stack`]
/// paints it before spawn.
#[cfg(feature = "bps-track")]
#[link_section = ".sram89"]
#[used]
static mut CORE1_STACK: core::mem::MaybeUninit<[usize; CORE1_STACK_WORDS]> =
    core::mem::MaybeUninit::uninit();

/// Paint Core 1's stack for the high-water mark, register it for the stack
/// limit, and hand it to `spawn`. Call once.
#[cfg(feature = "bps-track")]
fn core1_stack() -> StackAllocation {
    let lo = core::ptr::addr_of_mut!(CORE1_STACK) as *mut usize;
    stack_guard::paint(lo, CORE1_STACK_WORDS);
    stack_guard::set_core1_stack(lo, CORE1_STACK_WORDS);
    // SAFETY: called once, before spawn; nothing else uses this memory.
    unsafe { StackAllocation::from_raw_parts(lo, lo.add(CORE1_STACK_WORDS)) }
}

use adc_pio::AdcCapture;
use si2141::Si2141;

/// Tell the Boot ROM this is a secure executable image.
#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

/// Classic stage 4 / stage-3 ADC only.
#[cfg(not(feature = "bps-track"))]
const CAPTURE_WORDS: usize = 16_384;
/// Track after lock. Must fit **both** bootstrap CP peaks (partner @ 3640 samp
/// ≈ 582 µs) when p0 is aimed ~`CAPTURE_LEAD_US` into the buffer.
///
/// Geometry @ 6.25 Msps (one complex per DMA word after mix/÷4): partner peak
/// must land ≤ n−d−L. CAP_L1 (92k) leaves almost no headroom in striped RAM, so
/// this stays at 15_360 (2.46 ms). Pair with `CAPTURE_LEAD_US` = 1.2 ms so the
/// partner still fits; lead=2 ms put the partner off the end → track never
/// `detected`, eternal RELOCK thrash, zero L1. Hunt/re-acquire use CAP_L1.
#[cfg(feature = "bps-track")]
const CAPTURE_WORDS: usize = 15_360;

/// Lock / re-acquire: partner pair required; metric is min(peak0, peak1). Equal
/// to [`detect::PAIR_MIN_METRIC`] and the track's hit bar. A stray pair cannot
/// lock: the period solver needs three hits on one grid within 2 ms.
#[cfg(feature = "bps-track")]
const TRACK_LOCK_MET: f32 = 0.45;
/// Track hit after lock (min of pair). Slightly below lock for multipath fade.
#[cfg(feature = "bps-track")]
const TRACK_HIT_MET: f32 = 0.45;
/// Misses before falling back to free-run re-acquire hunt.
#[cfg(feature = "bps-track")]
const TRACK_MISS_REACQ: u32 = 6;
/// One good track hit is enough to attempt an early-gated L1 capture.
/// The long capture still has to see a bootstrap before it submits.
#[cfg(feature = "bps-track")]
const L1_AFTER_HITS: u32 = 1;
/// L1 dump: start capture this many µs *before* predicted p0 (p0 near buffer start).
/// 1.5 ms puts p0 about 9.4k samples in; CAP_L1 needs `L1_NEED_AFTER_6250`
/// (45k) after it and has 92k.
#[cfg(feature = "bps-track")]
const L1_CAPTURE_LEAD_US: u64 = 1_500;
/// Max early-capture tries per L1 campaign before resuming track.
#[cfg(feature = "bps-track")]
const L1_MAX_TRIES: u32 = 16;
/// Back-off after a campaign runs out of capture tries (µs). A good L1 has
/// no cooldown: the next campaign starts on the following bootstrap.
#[cfg(feature = "bps-track")]
const L1_RETRY_BACKOFF_US: u64 = 1_500_000;
/// A finished decode is picked up mid-wait only this long before the slot:
/// result handling and logging have to finish before the L1 capture starts.
#[cfg(feature = "bps-track")]
const L1_PICKUP_MIN_US: u64 = 3_000;
/// Slack between "now" and an L1 capture start for [`realign_dpll_next`].
/// Must stay strictly below `L1_PICKUP_MIN_US` minus result-handling time (~1 ms)
/// so an early wakeup never drops the frame it woke up to catch.
#[cfg(feature = "bps-track")]
const L1_REALIGN_MARGIN_US: u64 = 1_000;
/// The bootstrap sits ~9.4k samples into an L1 capture (1.5 ms lead) and its
/// partner 3.6k later. Detect on this prefix first: the full 92k pass took
/// ~160 ms with Core 1 idle.
#[cfg(feature = "bps-track")]
const L1_DETECT_PREFIX: usize = 20_480;
/// Expected locked L1 symbol-0 CP argmax (`L1_CAPTURE_LEAD_US = 1.5 ms`) and
/// `±120 µs` search half-window (`7800..9300`).
#[cfg(feature = "bps-track")]
const L1_DETECT_PEAK_EST: usize = 8_550;
#[cfg(feature = "bps-track")]
const L1_DETECT_HALF_WIN: usize = 750;
/// DMA capture length (words) for confirmed single-symbol preambles
/// (`p0 ≤ 9.7k` + bootstrap + GI search + 32K/GI4864 symbol ≤ `58k` words).
#[cfg(feature = "bps-track")]
const L1_CAP_SINGLE_WORDS: usize = 60_000;
/// No good L1 for this long → HoldoverL1. Only after acquisition complete.
#[cfg(feature = "bps-track")]
const L1_HOLDOVER_US: u64 = 60_000_000;
/// Consecutive L1 fails before HoldoverL1 (post-acquisition only).
#[cfg(feature = "bps-track")]
const L1_FAIL_STREAK_HOLDOVER: u32 = 12;
/// Require partner pair (min metric) before queueing L1.
#[cfg(feature = "bps-track")]
const L1_TRIGGER_MET: f32 = 0.50;
/// Partner spacing this far from the slow reference is a hopped peak.
/// The low clump sits ~30 samples off the median; the main mode is ~10.
#[cfg(feature = "bps-track")]
const SPACING_HOP_SAMPLES: i32 = 16;
/// Hits of spacing before the hop gate arms.
#[cfg(feature = "bps-track")]
const SPACING_HOP_MIN_HITS: u32 = 8;
/// Accepted L1s of the same preamble before auto-lock (manual `AT+PS=` still wins).
#[cfg(feature = "bps-track")]
const PS_AUTO_LOCK_OK: u32 = 5;
/// Consecutive L1 failures that drop the auto lock. Independent of HoldoverL1.
#[cfg(feature = "bps-track")]
const PS_AUTO_UNLOCK_FAIL: u32 = 30;

/// Cached products for AT GETs (plan 02).
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
struct AtStatus {
    freq_hz: u32,
    channel: Option<u8>,
    last_bsid: Option<u16>,
    last_tai_sec: u32,
    last_tai_ns: u32,
    n_l1_ok: u32,
    n_boot_hits: u32,
    last_cfo_hz: f32,
    last_phase_ns: i64,
    mode: at_cmd::OpMode,
    last_rssi: i8,
    /// Forced preamble_structure for L1 (`None` ⇒ auto lock, else signaling).
    ps_hint: Option<u8>,
    /// Pending `AT+PLPCAP`: (offset µs after the bootstrap CP start, words; 0 = all).
    plp_cap: Option<(u32, u32)>,
    /// preamble_structure and L1-Basic FEC mode of the last good L1.
    last_ps: u8,
    last_fec_mode: u8,
}

#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
impl AtStatus {
    fn new(freq_hz: u32) -> Self {
        Self {
            freq_hz,
            channel: board::us_atsc_hz_to_channel(freq_hz),
            last_bsid: None,
            last_tai_sec: 0,
            last_tai_ns: 0,
            n_l1_ok: 0,
            n_boot_hits: 0,
            last_cfo_hz: f32::NAN,
            last_phase_ns: 0,
            mode: at_cmd::OpMode::Hunt,
            last_rssi: -128,
            ps_hint: None,
            plp_cap: None,
            last_ps: 0xFF,
            last_fec_mode: 0,
        }
    }
}

/// Spin until TIMER0's low word reaches `until` (µs), or the byte at `flag`
/// equals `want` (`flag` null = no flag). Returns 1 on the flag, 0 on time.
///
/// RAM-resident and calls nothing: Core 0 spends most of each decode in its
/// wait loops, and running them from flash competed with Core 1 for the
/// shared XIP cache. Code placement alone moved Core 1's channel estimate
/// between ~97 and ~180 ms.
#[cfg(feature = "bps-track")]
#[cfg_attr(not(feature = "psram-tables"), link_section = ".data.ramfunc")]
#[cfg_attr(feature = "psram-tables", link_section = ".sram_text")]
#[inline(never)]
unsafe extern "C" fn spin_ram(until: u32, flag: *const u8, want: u32) -> u32 {
    const TIMERAWL: *const u32 = 0x400b_0028 as *const u32;
    loop {
        if !flag.is_null() && core::ptr::read_volatile(flag) as u32 == want {
            return 1;
        }
        if (core::ptr::read_volatile(TIMERAWL).wrapping_sub(until) as i32) >= 0 {
            return 0;
        }
    }
}

/// Spin in RAM until `deadline`, stepping out once a millisecond (while more
/// than 2 ms remain) to service USB and run `on_tick(now_us)`. With `l1_flag`,
/// also return early (`true`) when a finished L1 decode is waiting and at least
/// [`L1_PICKUP_MIN_US`] remain.
#[cfg(feature = "bps-track")]
fn wait_ram(
    timer: &hal::Timer<hal::timer::CopyableTimer0>,
    deadline: u64,
    l1_flag: bool,
    mut on_tick: impl FnMut(u64),
) -> bool {
    loop {
        let now = timer.get_counter().ticks();
        if now >= deadline {
            return false;
        }
        let remain = deadline - now;
        // Last stretch before a capture: no USB, no PPS drain, and no early L1 pickup.
        let chunk_end = if remain > 2_000 { now + 1_000 } else { deadline };
        let watch = l1_flag && remain > L1_PICKUP_MIN_US;
        let flag = if watch { l1_ipc::state_ptr() } else { core::ptr::null() };
        if unsafe { spin_ram(chunk_end as u32, flag, l1_ipc::ST_RESULT_READY as u32) } == 1 {
            return true;
        }
        if remain > 2_000 {
            #[cfg(feature = "usb-cdc")]
            usb_io::service();
            on_tick(timer.get_counter().ticks());
        }
    }
}

/// Idle wait until next bootstrap capture (`deadline_us`, TIMER0).
/// USB + `on_tick` only when ≥2 ms remain — never steal the capture window.
#[cfg(feature = "bps-track")]
fn wait_until_us(
    timer: &hal::Timer<hal::timer::CopyableTimer0>,
    deadline: u64,
    on_tick: impl FnMut(u64),
) {
    let _ = wait_ram(timer, deadline, false, on_tick);
}

/// True when T_air is known and we have a few quality L1s (holdover allowed).
#[cfg(feature = "bps-track")]
fn l1_acquired(dpll: &dpll::FrameDpll, n_l1_ok: u32) -> bool {
    dpll.t_air_valid && n_l1_ok >= 2
}

/// Bootstrap FLL is off and the L1 integral owns ppb.
/// `n_l1_ok` is the count before the fix being applied, so the third
/// accepted L1 is the first integral update (`on_l1` sets TimeLock after).
#[cfg(feature = "bps-track")]
fn l1_rate_locked(dpll: &dpll::FrameDpll, n_l1_ok: u32) -> bool {
    // HoldoverL1 is a run of failed or gated L1s, not a bad rate, so the next good
    // fix still goes through the PI. Sparse stations hit this state often.
    l1_acquired(dpll, n_l1_ok)
        && matches!(
            dpll.lock,
            dpll::LockState::TimeLock | dpll::LockState::HoldoverL1
        )
}

/// Track slots after a lock before the wrong-period guard may act.
#[cfg(feature = "bps-track")]
const WRONG_PERIOD_SLOTS: u32 = 16;

/// An alternate path must beat the first-arrival stamp's residual by this
/// much to be used (ns). Well under the ~2.6 us path spacing, well over the
/// ~100 ns fix noise.
#[cfg(feature = "bps-track")]
const TAP_SWITCH_NS: i64 = 500;
/// ... and land this close to the timebase's prediction (ns). A timebase
/// that is itself microseconds off cannot arbitrate; keep the first arrival.
#[cfg(feature = "bps-track")]
const TAP_MATCH_MAX_NS: i64 = 1_000;

/// Pick the symbol-0 path whose stamp best matches the locked timebase.
/// Rewrites `t_stamp` and returns the candidate used (0 = first arrival,
/// 1.. = `l1.zc_alt`). Before the rate is learned and two fixes are in, the
/// first arrival is always used.
#[cfg(feature = "bps-track")]
#[allow(clippy::too_many_arguments)]
fn select_tap(
    tb: &timebase::Timebase,
    n_l1_ok: u32,
    tai: timebase::Time96,
    t_p0_tb: timebase::Time96,
    p0_stamp: usize,
    stamp_index: usize,
    l1: &l1dec::L1Result,
    cal_delay_ns: i64,
    t_stamp: &mut timebase::Time96,
) -> u8 {
    if !tb.rate_learned() || n_l1_ok < 2 || !l1.zc_lag.is_finite() {
        return 0;
    }
    let resid = |t: timebase::Time96| timebase::Time96::diff_ns(tai, t) - cal_delay_ns;
    let e0 = resid(*t_stamp).abs();
    let mut best = (e0, *t_stamp, 0u8);
    for (k, &alt) in l1.zc_alt.iter().enumerate() {
        let Some(dns) = l1dec::stamp_correction_ns(p0_stamp, stamp_index, alt) else {
            continue;
        };
        let mut t = t_p0_tb;
        t.add_ns(dns);
        let e = resid(t).abs();
        if e <= TAP_MATCH_MAX_NS && e + TAP_SWITCH_NS <= best.0 {
            best = (e, t, (k + 1) as u8);
        }
    }
    *t_stamp = best.1;
    best.2
}

/// Auto preamble lock. Manual `AT+PS=` is separate and is not cleared here.
#[cfg(feature = "bps-track")]
struct PsAuto {
    locked: Option<u8>,
    run_ps: Option<u8>,
    run_n: u32,
    rf_hz: u32,
}

/// `AT+PS?` mirror (0xFF = no auto lock). Core0 only.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
static mut PS_AUTO_LOCKED: u8 = 0xFF;

#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn ps_auto_now() -> Option<u8> {
    // SAFETY: Core0 only, same as `at_cmd::log_level`.
    let v = unsafe { PS_AUTO_LOCKED };
    if v < 160 {
        Some(v)
    } else {
        None
    }
}

#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn publish_ps_auto(ps: Option<u8>) {
    // SAFETY: Core0 only.
    unsafe { PS_AUTO_LOCKED = ps.unwrap_or(0xFF) }
}

#[cfg(all(feature = "bps-track", not(feature = "usb-cdc")))]
fn publish_ps_auto(_ps: Option<u8>) {}

#[cfg(feature = "bps-track")]
impl PsAuto {
    fn new(rf_hz: u32) -> Self {
        Self {
            locked: None,
            run_ps: None,
            run_n: 0,
            rf_hz,
        }
    }

    /// Count an accepted L1. Lock after [`PS_AUTO_LOCK_OK`] of the same PS
    /// unless a manual hint is set (that hint keeps winning at submit time).
    fn on_ok(&mut self, ps: u8, manual: bool) {
        if ps >= 160 {
            return;
        }
        if self.run_ps == Some(ps) {
            self.run_n = self.run_n.saturating_add(1);
        } else {
            self.run_ps = Some(ps);
            self.run_n = 1;
        }
        if self.run_n >= PS_AUTO_LOCK_OK && self.locked.is_none() && !manual {
            self.locked = Some(ps);
            publish_ps_auto(self.locked);
            let n = self.run_n;
            info!("PS lock ps={=u8} after {=u32} OK", ps, n);
            #[cfg(feature = "usb-cdc")]
            usb_io::log_fmt(format_args!("PS lock ps={ps} after {n} OK"));
        }
    }

    /// Any L1 failure breaks the success run. 30 in a row drops the auto lock.
    fn on_fail(&mut self, streak: u32) {
        self.run_ps = None;
        self.run_n = 0;
        if streak >= PS_AUTO_UNLOCK_FAIL {
            if let Some(ps) = self.locked.take() {
                publish_ps_auto(None);
                info!("PS unlock ps={=u8} fail_streak={=u32}", ps, streak);
                #[cfg(feature = "usb-cdc")]
                usb_io::log_fmt(format_args!("PS unlock ps={ps} fail_streak={streak}"));
            }
        }
    }

    /// Drop the auto lock only when the RF center actually changes.
    /// Same-Hz wake / retune keeps it. Only AT retune calls this.
    #[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
    fn on_rf(&mut self, hz: u32) {
        if hz == self.rf_hz {
            return;
        }
        self.rf_hz = hz;
        self.run_ps = None;
        self.run_n = 0;
        if let Some(ps) = self.locked.take() {
            publish_ps_auto(None);
            info!("PS unlock ps={=u8} channel", ps);
            #[cfg(feature = "usb-cdc")]
            usb_io::log_fmt(format_args!("PS unlock ps={ps} channel"));
        }
    }
}

/// Side effects from AT handling that need peripherals / control flow.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum AtEffect {
    None,
    /// Soft re-hunt (AT+RST).
    Rehunt,
    /// Enter tuner/ADC low-power standby.
    Standby,
    /// Full MCU reboot into application.
    Reboot,
    /// Reboot into ROM BOOTSEL (UF2 / picoboot).
    Dfu,
    /// Restart L1 campaign soon (e.g. after AT+PS= so the hint is used).
    KickL1,
}

/// Drain AT TX a few ms so OK is seen before reboot/standby side effects.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn usb_flush_brief(delay: &mut cortex_m::delay::Delay) {
    for _ in 0..30 {
        usb_io::service();
        delay.delay_ms(1);
    }
}

#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn mcu_reboot(kind: AtEffect) -> ! {
    use hal::reboot::{reboot, RebootArch, RebootKind};
    match kind {
        AtEffect::Dfu => reboot(
            RebootKind::BootSel {
                picoboot_disabled: false,
                msd_disabled: false,
            },
            RebootArch::Arm,
        ),
        _ => reboot(RebootKind::Normal, RebootArch::Arm),
    }
}

/// J3 sync input pin type (floating, SIO). The stamp is PIO1 SM2; this pin
/// is only the level read and stays off the GPIO IRQ.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
type SyncInPin = hal::gpio::Pin<
    hal::gpio::bank0::Gpio26,
    hal::gpio::FunctionSio<hal::gpio::SioInput>,
    hal::gpio::PullNone,
>;

/// GPIO27 `GPI_DRV`. Low selects the 50 Ω input buffer, high the Hi-Z buffer.
/// See [`board::PIN_GPI_DRV`]. `force_hiz` (`AT+PPSHIZ=1`) keeps the Hi-Z buffer
/// when PPS arm or `AT+PPSDIFF` call [`OutputPin::set_low`].
struct GpiDrv<P> {
    pin: P,
    force_hiz: bool,
}

impl<P: OutputPin> ErrorType for GpiDrv<P> {
    type Error = P::Error;
}

impl<P: OutputPin> OutputPin for GpiDrv<P> {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        if self.force_hiz {
            self.pin.set_high()
        } else {
            self.pin.set_low()
        }
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.pin.set_high()
    }
}

/// Live J3 buffer. Forced Hi-Z wins. Otherwise PPS arm or PPSDIFF selects 50 Ω,
/// and idle stays on the Hi-Z buffer (boot default).
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn j3_buf_hiz(force_hiz: bool, pps_oe_on: bool, ppsdiff_on: bool) -> bool {
    force_hiz || !(pps_oe_on || ppsdiff_on)
}

/// Apply one AT command against live track state.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn handle_at<P: OutputPin>(
    line: &str,
    st: &mut AtStatus,
    dpll: &mut dpll::FrameDpll,
    tb: &timebase::Timebase,
    pending_retune_hz: &mut Option<u32>,
    pps_in: &mut pps_pio::PpsIn,
    pps_diff: &mut pps_diff::PpsDiff,
    sync_in: &mut SyncInPin,
    buf_oe: &mut GpiDrv<P>,
    pps_oe_on: bool,
) -> AtEffect {
    use at_cmd::AtAction;
    let action = at_cmd::parse(line);
    match action {
        AtAction::Ping => {
            usb_io::respond_ok();
            AtEffect::None
        }
        AtAction::Identity => {
            usb_io::respond_ok_with(at_cmd::fmt_identity().as_str());
            AtEffect::None
        }
        AtAction::Reset => {
            st.mode = at_cmd::OpMode::Hunt;
            st.n_boot_hits = 0;
            st.n_l1_ok = 0;
            st.last_bsid = None;
            dpll.lock = dpll::LockState::Cold;
            usb_io::respond_ok();
            usb_io::log_write("AT+RST: track soft-reset → HUNT");
            AtEffect::Rehunt
        }
        AtAction::TuneChannel(ch) => match board::us_atsc_channel_hz(ch) {
            Some(hz) => {
                *pending_retune_hz = Some(hz);
                st.channel = Some(ch);
                st.freq_hz = hz;
                st.mode = at_cmd::OpMode::Retune;
                usb_io::respond_ok();
                usb_io::log_fmt(format_args!("AT+TUNE={ch} → {hz} Hz (cooperative)"));
                AtEffect::None
            }
            None => {
                usb_io::respond_error();
                AtEffect::None
            }
        },
        AtAction::TuneFreq(hz) => {
            *pending_retune_hz = Some(hz);
            st.freq_hz = hz;
            st.channel = board::us_atsc_hz_to_channel(hz);
            st.mode = at_cmd::OpMode::Retune;
            usb_io::respond_ok();
            usb_io::log_fmt(format_args!("AT+FREQ={hz} (cooperative)"));
            AtEffect::None
        }
        AtAction::QueryChannel => {
            let mut body: heapless::String<96> = heapless::String::new();
            let ch = st.channel.map(|c| c as i32).unwrap_or(-1);
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!("+CH: {},{},{}", ch, st.freq_hz, st.last_rssi),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::SetDelay(ns) => {
            dpll.cal_delay_ns = ns;
            usb_io::respond_ok();
            usb_io::log_fmt(format_args!("AT+DELAY={ns} ns"));
            AtEffect::None
        }
        AtAction::QueryDelay => {
            let mut body: heapless::String<48> = heapless::String::new();
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!("+DELAY: {}", dpll.cal_delay_ns),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::QueryTime => {
            let (sec, ns) = {
                if st.n_l1_ok > 0 && st.last_tai_sec != 0 {
                    (st.last_tai_sec, st.last_tai_ns)
                } else {
                    tb.t.to_sec_ns()
                }
            };
            let lock = match dpll.lock {
                dpll::LockState::Cold => 0u8,
                dpll::LockState::RateLock => 1u8,
                dpll::LockState::TimeLock => 2u8,
                dpll::LockState::HoldoverL1 => 3u8,
                dpll::LockState::HoldoverFull => 4u8,
            };
            let mut body: heapless::String<80> = heapless::String::new();
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!("+TIME: {sec}.{ns:09},LOCK={lock}"),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::QueryBsid => {
            if let Some(b) = st.last_bsid {
                let mut body: heapless::String<32> = heapless::String::new();
                let _ = core::fmt::Write::write_fmt(&mut body, format_args!("+BSID: 0x{b:04X}"));
                usb_io::respond_ok_with(body.as_str());
            } else {
                usb_io::respond_error();
            }
            AtEffect::None
        }
        AtAction::QueryStatus => {
            let lock = match dpll.lock {
                dpll::LockState::Cold => 0u8,
                dpll::LockState::RateLock => 1u8,
                dpll::LockState::TimeLock => 2u8,
                dpll::LockState::HoldoverL1 => 3u8,
                dpll::LockState::HoldoverFull => 4u8,
            };
            let ch = st.channel.map(|c| c as i32).unwrap_or(-1);
            let mut body: heapless::String<160> = heapless::String::new();
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!(
                    "+STATUS: lock={lock},boot={boot},nco_ppb={ppb},cfo={cfo},l1_ok={l1},phase_ns={ph},ch={ch},delay={del}",
                    boot = st.n_boot_hits,
                    ppb = tb.ppb,
                    cfo = st.last_cfo_hz,
                    l1 = st.n_l1_ok,
                    ph = st.last_phase_ns,
                    del = dpll.cal_delay_ns,
                ),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::QueryMode => {
            let mut body: heapless::String<32> = heapless::String::new();
            let _ =
                core::fmt::Write::write_fmt(&mut body, format_args!("+MODE: {}", st.mode.as_str()));
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::ScanNotImplemented => {
            usb_io::respond_error();
            AtEffect::None
        }
        AtAction::SetLogLevel(l) => {
            at_cmd::set_log_level(l);
            usb_io::respond_ok();
            AtEffect::None
        }
        AtAction::QueryLogLevel => {
            let mut body: heapless::String<24> = heapless::String::new();
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!("+LOG: {}", at_cmd::log_level()),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::Standby => {
            st.mode = at_cmd::OpMode::Standby;
            usb_io::respond_ok();
            usb_io::log_write("AT+STANDBY: tuner standby + ADC PWRDWN");
            AtEffect::Standby
        }
        AtAction::Wake => {
            // Cooperative: same path as AT+TUNE — exit standby + retune last Hz.
            *pending_retune_hz = Some(st.freq_hz);
            st.mode = at_cmd::OpMode::Retune;
            usb_io::respond_ok();
            usb_io::log_fmt(format_args!(
                "AT+WAKE → retune {} Hz (exit standby if needed)",
                st.freq_hz
            ));
            AtEffect::None
        }
        AtAction::Reboot => {
            usb_io::respond_ok();
            usb_io::log_write("AT+REBOOT: MCU reset");
            AtEffect::Reboot
        }
        AtAction::Dfu => {
            usb_io::respond_ok();
            usb_io::log_write("AT+DFU: reboot to BOOTSEL");
            AtEffect::Dfu
        }
        AtAction::SetPs(ps) => {
            st.ps_hint = Some(ps);
            usb_io::respond_ok();
            usb_io::log_fmt(format_args!(
                "AT+PS={ps} force on; next L1 uses src=hint (not boot sig)"
            ));
            // Kick a new L1 campaign so the hint is not stuck behind cooldown.
            AtEffect::KickL1
        }
        AtAction::ClearPs => {
            st.ps_hint = None;
            usb_io::respond_ok();
            if let Some(ps) = ps_auto_now() {
                usb_io::log_fmt(format_args!("AT+PS= cleared (auto ps={ps} still locked)"));
            } else {
                usb_io::log_write("AT+PS= cleared (L1 needs boot sig)");
            }
            AtEffect::None
        }
        AtAction::QueryPs => {
            let mut body: heapless::String<32> = heapless::String::new();
            match st.ps_hint {
                Some(ps) => {
                    let _ =
                        core::fmt::Write::write_fmt(&mut body, format_args!("+PS: {ps},SRC=HINT"));
                }
                None => match ps_auto_now() {
                    Some(ps) => {
                        let _ = core::fmt::Write::write_fmt(
                            &mut body,
                            format_args!("+PS: {ps},SRC=AUTO"),
                        );
                    }
                    None => {
                        let _ = core::fmt::Write::write_str(&mut body, "+PS: NONE,SRC=SIG");
                    }
                },
            }
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::SetPpsDiff(hz) => {
            if hz > 0 {
                pps_diff.enable(hz, sync_in, buf_oe, pps_in);
                usb_io::respond_ok();
                // Always print (not gated by AT+LOG) so bring-up is visible.
                {
                    let mut s: heapless::String<120> = heapless::String::new();
                    let buf = if buf_oe.force_hiz { "hiz" } else { "50ohm" };
                    let _ = core::fmt::Write::write_fmt(
                        &mut s,
                        format_args!(
                            "AT+PPSDIFF={hz} J3→GPIO26 {buf} pio=1 inte={} pin={}",
                            pps_diff.inte_edge_high() as u8,
                            pps_diff.pin_hi,
                        ),
                    );
                    usb_io::log_always(s.as_str());
                }
            } else {
                pps_diff.disable(sync_in, buf_oe, pps_oe_on, pps_in);
                usb_io::respond_ok();
                usb_io::log_write("AT+PPSDIFF=0");
            }
            AtEffect::None
        }
        AtAction::SetPpsHiz(en) => {
            // GPIO27 high: U10 gate 2 output on (Hi-Z path), gate 1 off, R8 off J3.
            // Low: gate 1 on (50 Ω path). Sticky so PPS arm / PPSDIFF cannot flip it.
            buf_oe.force_hiz = en;
            if j3_buf_hiz(en, pps_oe_on, pps_diff.enabled) {
                buf_oe.set_high().ok();
                usb_io::log_write(if en {
                    "AT+PPSHIZ=1 J3 Hi-Z buffer"
                } else {
                    "AT+PPSHIZ=0 J3 Hi-Z buffer"
                });
            } else {
                buf_oe.set_low().ok();
                usb_io::log_write("AT+PPSHIZ=0 J3 50ohm buffer");
            }
            usb_io::respond_ok();
            AtEffect::None
        }
        AtAction::QueryPpsJit => {
            // Dual-interleaved PPS-in pairing stats (even/odd 1-cycle phase hits,
            // orphan skews, peak DMA ring depth), initial PPS-out arm latency,
            // and ADC flush count.
            let (n_even, n_odd, n_skew) = pps_in.pairing_stats();
            let ring_max = pps_in.ring_max();
            let arm = pps_pio::arm_latency_stats();
            let flushed = unsafe { adc_pio::LAST_FLUSHED };
            let mut body: heapless::String<192> = heapless::String::new();
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!(
                    "+PPSJIT: sys_hz={} in_pair=(even={},odd={},skew={}) ring_max={} out_arm={:?} cap_flushed={}",
                    board::SYS_CLOCK_HZ,
                    n_even,
                    n_odd,
                    n_skew,
                    ring_max,
                    arm,
                    flushed
                ),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::QueryMem => {
            let (u0, s0) = stack_guard::core0_usage();
            let (u1, s1) = stack_guard::core1_usage();
            let mut body: heapless::String<160> = heapless::String::new();
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!("+MEM: core0_stack={}/{} core1_stack={}/{}", u0, s0, u1, s1),
            );
            if let Some((c, cfsr, hfsr)) = stack_guard::last_fault() {
                let _ = core::fmt::Write::write_fmt(
                    &mut body,
                    format_args!(" last_fault=core{} CFSR={:08x} HFSR={:02x}", c, cfsr, hfsr),
                );
            }
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::QueryQmi => {
            // QMI: M0 = flash window (CS0), M1 = PSRAM window (CS1).
            let q = 0x400d_0000 as *const u32;
            let r = |off: usize| unsafe { core::ptr::read_volatile(q.add(off / 4)) };
            let mut body: heapless::String<128> = heapless::String::new();
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!(
                    "+QMI: M0_TIMING={:08x} M0_RFMT={:08x} M0_RCMD={:08x} M1_TIMING={:08x} M1_RFMT={:08x}",
                    r(0x0c),
                    r(0x10),
                    r(0x14),
                    r(0x20),
                    r(0x24)
                ),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::SetFreeRun(on) => {
            timebase::request_free_run(on);
            usb_io::respond_ok();
            AtEffect::None
        }
        AtAction::QueryFreeRun => {
            let mut body: heapless::String<48> = heapless::String::new();
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!("+FREERUN: {},{}", u8::from(tb.free_run), tb.ppb),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::SetPi(tau, lpf) => {
            timebase::set_pi_params(tau, lpf);
            usb_io::respond_ok();
            usb_io::log_fmt(format_args!("AT+PI={tau},{lpf} (freq-steered)"));
            AtEffect::None
        }
        AtAction::QueryPi => {
            let (tau_max, lpf, cur_tau, e_lpf, prop_mppb) = tb.pi_info();
            let mut body: heapless::String<128> = heapless::String::new();
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!(
                    "+PI: tau={tau_max},lpf={lpf},cur_tau={:.0},e_lpf_ns={e_lpf},prop_mppb={prop_mppb}",
                    cur_tau
                ),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::SetPlpLog(en) => {
            plp_log::set_enabled(en);
            usb_io::respond_ok();
            AtEffect::None
        }
        AtAction::PlpCap(us, words) => {
            st.plp_cap = Some((us, words));
            usb_io::respond_ok();
            AtEffect::None
        }
        AtAction::QueryPlp => {
            let mut body: heapless::String<64> = heapless::String::new();
            plp_log::query(&mut body);
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::QueryPpsHiz => {
            let mut body: heapless::String<32> = heapless::String::new();
            let buf = if j3_buf_hiz(buf_oe.force_hiz, pps_oe_on, pps_diff.enabled) {
                "HIZ"
            } else {
                "50"
            };
            let _ = core::fmt::Write::write_fmt(
                &mut body,
                format_args!("+PPSHIZ: {},BUF={buf}", u8::from(buf_oe.force_hiz)),
            );
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::QueryPpsDiff => {
            let mut body: heapless::String<192> = heapless::String::new();
            if !pps_diff.enabled {
                let _ = core::fmt::Write::write_str(&mut body, "+PPSDIFF: 0");
            } else {
                let _ = core::fmt::Write::write_fmt(
                    &mut body,
                    format_args!(
                        "+PPSDIFF: {},n={},last_ns={},last_ps={},mean_ns={},rms_ns={},drop={},noise={},isr={},soft={},pin={},irq_ok={},inte={},src={}",
                        pps_diff.hz,
                        pps_diff.n,
                        pps_diff.last_diff_ns,
                        pps_diff.last_diff_ps,
                        pps_diff.mean_ns(),
                        pps_diff.rms_ns(),
                        pps_diff.dropped(),
                        pps_diff.noise(),
                        pps_diff.isr_edges(),
                        pps_diff.n_soft,
                        pps_diff.pin_hi,
                        pps_diff.irq_ok,
                        pps_diff.inte_edge_high() as u8,
                        pps_diff.last_src,
                    ),
                );
            }
            usb_io::respond_ok_with(body.as_str());
            AtEffect::None
        }
        AtAction::Error => {
            usb_io::respond_error();
            AtEffect::None
        }
        AtAction::Ignore => AtEffect::None,
    }
}

/// Apply non-query AT side effects. Reboot/DFU never return.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn apply_at_effect(
    effect: AtEffect,
    delay: &mut cortex_m::delay::Delay,
    rehunt: &mut bool,
    pending_standby: &mut bool,
    pending_l1_kick: &mut bool,
) {
    match effect {
        AtEffect::None => {}
        AtEffect::Rehunt => {
            // New channel: the cached L1-Basic belongs to the old station.
            #[cfg(feature = "bps-track")]
            l1dec::invalidate_l1b_cache();
            *rehunt = true;
        }
        AtEffect::Standby => *pending_standby = true,
        AtEffect::KickL1 => *pending_l1_kick = true,
        AtEffect::Reboot | AtEffect::Dfu => {
            usb_flush_brief(delay);
            mcu_reboot(effect);
        }
    }
}

/// Forced idle between bootstrap capture/detect: pump USB + apply AT.
/// Never call during ADC capture/detect.
/// Returns true if soft re-hunt was requested (e.g. AT+RST).
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn usb_idle_between<P: OutputPin>(
    delay: &mut cortex_m::delay::Delay,
    ms: u32,
    at_st: &mut AtStatus,
    dpll: &mut dpll::FrameDpll,
    tb: &timebase::Timebase,
    pending_retune_hz: &mut Option<u32>,
    pending_standby: &mut bool,
    pending_l1_kick: &mut bool,
    pps_in: &mut pps_pio::PpsIn,
    pps_diff: &mut pps_diff::PpsDiff,
    sync_in: &mut SyncInPin,
    buf_oe: &mut GpiDrv<P>,
    pps_oe_on: bool,
) -> bool {
    let mut rehunt = false;
    for _ in 0..ms {
        usb_io::service();
        while let Some(line) = usb_io::take_line() {
            let effect = handle_at(
                line.as_str(),
                at_st,
                dpll,
                tb,
                pending_retune_hz,
                pps_in,
                pps_diff,
                sync_in,
                buf_oe,
                pps_oe_on,
            );
            apply_at_effect(effect, delay, &mut rehunt, pending_standby, pending_l1_kick);
            usb_io::service();
        }
        delay.delay_ms(1);
    }
    usb_io::service();
    while let Some(line) = usb_io::take_line() {
        let effect = handle_at(
            line.as_str(),
            at_st,
            dpll,
            tb,
            pending_retune_hz,
            pps_in,
            pps_diff,
            sync_in,
            buf_oe,
            pps_oe_on,
        );
        apply_at_effect(effect, delay, &mut rehunt, pending_standby, pending_l1_kick);
        usb_io::service();
    }
    rehunt
}

/// Drain PIO-latched edges → timebase residual; log completed 1 Hz samples.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn service_pps_diff(
    pps_in: &mut pps_pio::PpsIn,
    pps_diff: &mut pps_diff::PpsDiff,
    tb: &mut timebase::Timebase,
    now_us: u64,
    buf_oe: &mut impl OutputPin,
) {
    for _ in 0..2 {
        let Some(s) = pps_diff.poll(tb, now_us, buf_oe, pps_in) else {
            break;
        };
        let (sec, ns) = s.tai.to_sec_ns();
        // Always emit on the CDC log when capture is on (user is measuring PPS in).
        if s.edges > 1 {
            usb_io::log_fmt(format_args!(
                "+PPSDIFF: ext-int_ns={}, tai={sec}.{ns:09}, gap_ms={}, src={}, pin={}, ps={}, edges={}",
                s.diff_ns, s.gap_ms, pps_diff.last_src, pps_diff.pin_hi, s.diff_ps, s.edges
            ));
        } else {
            usb_io::log_fmt(format_args!(
                "+PPSDIFF: ext-int_ns={}, tai={sec}.{ns:09}, gap_ms={}, src={}, pin={}, ps={}",
                s.diff_ns, s.gap_ms, pps_diff.last_src, pps_diff.pin_hi, s.diff_ps
            ));
        }
        info!(
            "PPSDIFF ext-int_ns={=i64} ps={=i64} tai={=u32}.{=u32:09} gap_ms={=u32} src={=u8} edges={=u32}",
            s.diff_ns, s.diff_ps, sec, ns, s.gap_ms, pps_diff.last_src, s.edges
        );
    }
}

/// Si2141 STANDBY + AD9283 PWRDWN (active-high).
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn enter_rf_standby<I2C, D, P>(
    tuner: &mut si2141::Si2141<I2C, D>,
    adc_pwrdwn: &mut P,
    at_st: &mut AtStatus,
) where
    I2C: I2c,
    D: embedded_hal::delay::DelayNs,
    P: OutputPin,
{
    match tuner.standby() {
        Ok(()) => usb_io::log_write("standby: Si2141 STANDBY ok"),
        Err(_) => usb_io::log_write("standby: Si2141 STANDBY failed"),
    }
    let _ = adc_pwrdwn.set_high();
    at_st.mode = at_cmd::OpMode::Standby;
}

/// Minimum interval between LIF amp steps (±STEP). Clip-protect on L1 may
/// lower immediately without waiting for this.
#[cfg(feature = "bps-track")]
const LIF_GAIN_COOLDOWN_US: u64 = 2_000_000;

/// Symmetric LIF amp decision: lower on ADC clip, raise when IF has headroom.
/// Returns `Some((new_amp, tag))`. Prefer clip protection over raise.
/// `allow_raise` false skips quiet-path increase (e.g. L1 only backs off).
#[cfg(feature = "bps-track")]
fn lif_amp_step(s: &detect::AdcStats, amp: u16, allow_raise: bool) -> Option<(u16, &'static str)> {
    use si2141::{
        DTV_LIF_OUT_AMP_MAX as MAX, DTV_LIF_OUT_AMP_MIN as MIN, DTV_LIF_OUT_AMP_STEP as STEP,
    };
    if s.saturating() && amp > MIN {
        Some(((amp - STEP).max(MIN), "hot"))
    } else if allow_raise && s.room_to_gain() && amp < MAX {
        Some(((amp + STEP).min(MAX), "quiet"))
    } else {
        None
    }
}

/// Wipe channel-specific DPLL / hit state after RF retune (hunt or track).
/// Keeps `cal_delay_ns`. Forces free-run period relearn on the new station.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn reset_track_after_retune(dpll: &mut dpll::FrameDpll) {
    let keep_delay = dpll.cal_delay_ns;
    *dpll = dpll::FrameDpll::new();
    dpll.cal_delay_ns = keep_delay;
}

/// Drop CFO-median and spacing-reference state that belongs to the previous RF.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn reset_rate_obs(cfo_ppb: &mut timebase::PpbMedian, spacing_ref: &mut i32, spacing_n: &mut u32) {
    cfo_ppb.clear();
    *spacing_ref = detect::SYM01_SPACING as i32;
    *spacing_n = 0;
}

/// Decode A/321 bootstrap signaling on a long CAP (Core1 idle) and seed the
/// DPLL next-bootstrap window. No-op once a window is already latched.
#[cfg(feature = "bps-track")]
fn try_apply_boot_sig(dpll: &mut dpll::FrameDpll, words: &[u32], p0_idx: usize) {
    if dpll.has_min_time() {
        return;
    }
    let Some(sig) = l1dec::decode_boot_signaling(words, p0_idx) else {
        return;
    };
    if !sig.timing_valid() {
        info!(
            "  boot sig weak q={=f32} bsr={=u8} tmin={=u16} s=[{=u8},{=u8},{=u8}]",
            sig.min_quality,
            sig.bsr_coefficient,
            sig.min_time_ms,
            sig.signal[0],
            sig.signal[1],
            sig.signal[2]
        );
        return;
    }
    dpll.apply_boot_sig(sig.min_time_ms, sig.min_time_hi_ms, sig.bsr_coefficient);
    info!(
        "  boot sig bsr={=u8} Fs={=u32} tmin={=u16}..{=u16}ms ps={=u8} q={=f32}",
        sig.bsr_coefficient,
        l1dec::bsr_hz(sig.bsr_coefficient),
        sig.min_time_ms,
        sig.min_time_hi_ms,
        sig.preamble_structure,
        sig.min_quality
    );
    #[cfg(feature = "usb-cdc")]
    usb_io::log_fmt(format_args!(
        "boot sig bsr={} tmin={}..{}ms ps={} q={}",
        sig.bsr_coefficient,
        sig.min_time_ms,
        sig.min_time_hi_ms,
        sig.preamble_structure,
        sig.min_quality
    ));
}

#[cfg(feature = "bps-track")]
fn apply_l1_boot_sig(dpll: &mut dpll::FrameDpll, l1: &l1dec::L1Result) {
    if l1.boot_bsr == l1dec::BSR_ATSC3_6MHZ && l1.boot_min_time_ms >= 50 {
        dpll.apply_boot_sig(l1.boot_min_time_ms, l1.boot_min_time_hi_ms, l1.boot_bsr);
    }
}

/// Cooperative retune; if `from_standby`, wake ADC + Si2141 then full ATSC LIF.
///
/// After API STANDBY the patch is still in RAM. Prefer warm wake (no cold
/// POWER_UP) so subsequent TUNE/property writes keep working.
///
/// On success: sample the IF and step `DTV_LIF_OUT` amp down if the AD9283 is
/// clipping (OTA often rails after a channel change). Returns `words` for
/// rebinding (`adc.capture` consumes the slice).
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn retune_si2141<I2C, D, P>(
    tuner: &mut si2141::Si2141<I2C, D>,
    adc_pwrdwn: &mut P,
    adc: &mut adc_pio::AdcCapture,
    mut words: &'static mut [u32],
    delay: &mut cortex_m::delay::Delay,
    at_st: &mut AtStatus,
    hz: u32,
    from_standby: bool,
    tag: &str,
) -> (&'static mut [u32], u16)
where
    I2C: I2c,
    D: embedded_hal::delay::DelayNs,
    P: OutputPin,
{
    at_st.mode = at_cmd::OpMode::Retune;
    usb_io::log_fmt(format_args!(
        "retune start ({tag}) {hz} Hz standby={from_standby}"
    ));
    let mut ok = true;
    let mut lif_amp = si2141::DTV_LIF_OUT_AMP_DEFAULT;
    if from_standby {
        let _ = adc_pwrdwn.set_low();
        match tuner.wake_from_standby() {
            Ok(()) => usb_io::log_write("wake: Si2141 warm/standby exit ok"),
            Err(_) => usb_io::log_fmt(format_args!(
                "wake: Si2141 failed st=0x{:02x} — trying LIF retune anyway",
                tuner.last_status()
            )),
        }
        // Always re-apply DTV props after standby (LO/IF were powered down).
        match tuner.tune_atsc_lif(hz, (board::LIF_HZ / 1000) as u16) {
            Ok(()) => {}
            Err(_) => {
                usb_io::log_write("retune: tune_atsc_lif failed — plain TUNE fallback");
                match tuner.tune(hz) {
                    Ok(()) => {
                        let _ = tuner.wait_tune(200);
                    }
                    Err(_) => {
                        usb_io::log_write("retune FAIL (after standby)");
                        at_st.mode = at_cmd::OpMode::Hunt;
                        ok = false;
                    }
                }
            }
        }
    } else {
        match tuner.tune(hz) {
            Ok(()) => {
                let _ = tuner.wait_tune(200);
            }
            Err(_) => {
                // LO write failed — chip may still be in standby if the flag
                // was wrong; try full wake + LIF once.
                usb_io::log_write("retune: plain TUNE failed — wake + LIF retry");
                let _ = adc_pwrdwn.set_low();
                let _ = tuner.wake_from_standby();
                match tuner.tune_atsc_lif(hz, (board::LIF_HZ / 1000) as u16) {
                    Ok(()) => {}
                    Err(_) => {
                        usb_io::log_write("retune FAIL");
                        at_st.mode = at_cmd::OpMode::Hunt;
                        ok = false;
                    }
                }
            }
        }
    }
    if !ok {
        return (words, lif_amp);
    }

    at_st.freq_hz = hz;
    at_st.channel = board::us_atsc_hz_to_channel(hz);

    // LO settle, then LIF amp backoff if the new channel rails the ADC.
    // Retune re-applies default amp=16 via tune_atsc_lif on standby path; plain
    // TUNE keeps the previous amp — always re-assert a sane starting amp.
    let _ = tuner.agc_override_max(false);
    lif_amp = si2141::DTV_LIF_OUT_AMP_DEFAULT;
    let _ = tuner.set_lif_amp(lif_amp);
    delay.delay_ms(50);
    words = adc.capture(words);
    let mut stats = detect::adc_stats(words);
    if stats.saturating() {
        usb_io::log_fmt(format_args!(
            "retune: ADC hot pp={} rail={} — LIF amp backoff",
            stats.peak_to_peak(),
            stats.rail_fraction()
        ));
        for amp in [12u16, 8] {
            if tuner.set_lif_amp(amp).is_err() {
                continue;
            }
            lif_amp = amp;
            delay.delay_ms(50);
            words = adc.capture(words);
            stats = detect::adc_stats(words);
            usb_io::log_fmt(format_args!(
                "retune: amp={} pp={} rail={}",
                amp,
                stats.peak_to_peak(),
                stats.rail_fraction()
            ));
            if !stats.saturating() {
                break;
            }
        }
    } else if stats.peak_to_peak() < 16 {
        // Quiet IF on the new LO — brief AGC max then release (same as stage 3).
        usb_io::log_write("retune: ADC quiet — brief AGC max");
        if tuner.agc_override_max(true).is_ok() {
            delay.delay_ms(50);
            words = adc.capture(words);
            stats = detect::adc_stats(words);
            let _ = tuner.agc_override_max(false);
            usb_io::log_fmt(format_args!(
                "retune: after AGC max pp={}",
                stats.peak_to_peak()
            ));
        }
    }

    // RSSI after AGC/LIF settle (immediate post-TUNE often reads −128).
    delay.delay_ms(30);
    if let Ok(st) = tuner.tuner_status() {
        at_st.last_rssi = st.rssi;
        if st.freq_hz != 0 {
            at_st.freq_hz = st.freq_hz;
        }
    }
    usb_io::log_fmt(format_args!(
        "retune OK ({tag}) freq={} rssi={} pp={} amp={}",
        at_st.freq_hz,
        at_st.last_rssi,
        stats.peak_to_peak(),
        lif_amp
    ));
    at_st.mode = at_cmd::OpMode::Hunt;
    (words, lif_amp)
}

/// Seed CFO prior from bootstrap CP phase only (cold start).
///
/// Bootstrap delay-correlation is unambiguous within ±½ period (~±1.5 kHz) and
/// is biased against the pilot-refined L1 CFO. When `bias_hz` is valid (learned
/// `cfo_pilot − cfo_boot`), the seed is `unwrap(boot) + bias_hat`.
///
/// Near the wrap point the outer alias (boot±P) is preferred. Any finite value
/// inside the ppm-based search span for `rf_hz` is accepted. After the first
/// L1-derived prior, bootstrap estimates are no longer blended in.
#[cfg(feature = "bps-track")]
fn seed_cfo_from_bootstrap(prior: &mut Option<f32>, boot_hz: f32, rf_hz: u32, bias_hz: f32) {
    let span = l1dec::cfo_search_span_hz(rf_hz);
    if !(boot_hz.is_finite() && boot_hz.abs() > 1.0 && boot_hz.abs() <= span + 500.0) {
        return;
    }
    // Period-aware principal → outer alias (min-magnitude always kept the wrap).
    let best = l1dec::prefer_unwrapped_coarse_for_span(boot_hz, span);
    // A2: apply learned pilot−bootstrap bias (0 until first good pilot refine).
    // Bias itself may be ~±period when bootstrap wrapped (see update_cfo_boot_bias).
    let mut seed = best + bias_hz;
    if !seed.is_finite() {
        seed = best;
    } else if seed.abs() > span {
        // Prefer clamp to span edge over dropping bias entirely.
        seed = if seed > 0.0 { span } else { -span };
    }
    *prior = Some(match *prior {
        None => seed,
        Some(p) => 0.7 * p + 0.3 * seed, // IIR only while still cold-seeding
    });
}

/// IIR-update `cfo_bias ≈ cfo_pilot − unwrap(cfo_boot)` after a pilot-grade L1.
///
/// Seed applies the same unwrap (`prefer_unwrapped_coarse_for_span`) before
/// adding bias, so bias is only the residual pilot−bootstrap offset on the
/// chosen fold (~tens–hundreds of Hz), not a full period. If unwrap ever picks
/// the wrong fold, sample ≈ ±period and the next seed self-corrects:
/// `unwrap(boot) + (−period) → principal`.
#[cfg(feature = "bps-track")]
fn update_cfo_boot_bias(bias_hz: &mut f32, bias_valid: &mut bool, boot_hz: f32, pilot_hz: f32) {
    if !(boot_hz.is_finite() && pilot_hz.is_finite() && boot_hz.abs() > 1.0 && pilot_hz.abs() > 1.0)
    {
        return;
    }
    let period = l1dec::bootstrap_cfo_period_hz();
    let boot_u = l1dec::prefer_unwrapped_coarse(boot_hz);
    let mut sample = pilot_hz - boot_u;
    // Fold residual into (−P/2, +P/2] (or near running bias once valid).
    let half = 0.5 * period;
    if *bias_valid {
        while sample - *bias_hz > half {
            sample -= period;
        }
        while sample - *bias_hz < -half {
            sample += period;
        }
        *bias_hz = 0.8 * *bias_hz + 0.2 * sample;
    } else {
        while sample > half {
            sample -= period;
        }
        while sample < -half {
            sample += period;
        }
        *bias_hz = sample;
        *bias_valid = true;
    }
    info!(
        "cfo bias_hat={=f32} Hz sample={=f32} boot={=f32} boot_u={=f32} pilot={=f32}",
        *bias_hz,
        pilot_hz - boot_u,
        boot_hz,
        boot_u,
        pilot_hz
    );
}

/// Log Core1 decode breakdown (ms + BP iters) — shows why L1 is slow.
/// RTT always; USB CDC when `AT+LOG=3` (verbose).
#[cfg(feature = "bps-track")]
fn log_l1_decode_stats(jid: u32, l1: &l1dec::L1Result) {
    let src = match l1.ps_src {
        l1dec::PS_SRC_HINT => "hint",
        l1dec::PS_SRC_SIGNAL => "sig",
        _ => "unk",
    };
    info!(
        "L1 decode job={=u32} ps={=u8} src={=str} fft={=u8}K fec={=u8} total_ms={=u32} ofdm_ms={=u32} l1b_ms={=u32} l1d_ms={=u32} bp_b={=u16}/{=u8} bp_d={=u16}/{=u8} synd_b={=u16} synd_d={=u16} gi={=f32} psc={=f32} n0={=f32} llr_s={=f32} b_ok={} d_ok={}",
        jid,
        l1.ps,
        src,
        l1.fft_k,
        l1.fec_mode,
        l1.total_ms,
        l1.ofdm_ms,
        l1.l1b_ms,
        l1.l1d_ms,
        l1.bp_iters_b,
        l1.bp_passes_b,
        l1.bp_iters_d,
        l1.bp_passes_d,
        l1.syndrome_b,
        l1.syndrome_d,
        l1.gi_norm,
        l1.pilot_score,
        l1.n0,
        l1.llr_s,
        l1.l1b_ok,
        l1.l1d_ok
    );
    #[cfg(feature = "usb-cdc")]
    {
        // Always surface forced-hint and unknown-ps outcomes at default log level.
        let always = l1.ps_src != l1dec::PS_SRC_SIGNAL || at_cmd::log_level() >= 3;
        if always && at_cmd::log_level() >= 1 {
            let ps_disp = if l1.ps == 0xFF { -1i16 } else { l1.ps as i16 };
            usb_io::log_fmt(format_args!(
                "L1dec job={jid} ps={ps_disp} src={src} fft={}K fec={} tot_ms={} ofdm_ms={} l1b_ms={} l1d_ms={} bp_b={}/{} bp_d={}/{} synd_b={} synd_d={} gi={} psc={} n0={} llr_s={} nfft={} fast={} gi_ms={} fft_ms={} eq_ms={} dft_ms={} pack_ms={} cfo={} gcfo={} b_ok={} d_ok={}",
                l1.fft_k,
                l1.fec_mode,
                l1.total_ms,
                l1.ofdm_ms,
                l1.l1b_ms,
                l1.l1d_ms,
                l1.bp_iters_b,
                l1.bp_passes_b,
                l1.bp_iters_d,
                l1.bp_passes_d,
                l1.syndrome_b,
                l1.syndrome_d,
                l1.gi_norm,
                l1.pilot_score,
                l1.n0,
                l1.llr_s,
                l1.n_fft,
                l1.ofdm_fast as u8,
                l1.ofdm_split_ms[0],
                l1.ofdm_split_ms[1],
                l1.ofdm_split_ms[2],
                l1.ofdm_split_ms[3],
                l1.ofdm_split_ms[4],
                l1.cfo_hz,
                l1.gi_cfo_hz,
                l1.l1b_ok as u8,
                l1.l1d_ok as u8,
            ));
            if l1.ps_src == l1dec::PS_SRC_UNKNOWN {
                if l1.boot_sig_q.is_finite() {
                    // Good air is typically q≫15 with s1==2. Stuck q~10 + random s
                    // is LO/spur (common on ch7), not a near-miss — force
                    // PS to split "mode unknown" from "OFDM can't lock either".
                    usb_io::log_fmt(format_args!(
                        "L1: boot sig weak q={} s=[{},{},{}] bsr={} tmin={}ms (need q>12, bsr==2, s2<160) — try AT+PS=110",
                        l1.boot_sig_q,
                        l1.boot_sig_s[0],
                        l1.boot_sig_s[1],
                        l1.boot_sig_s[2],
                        l1.boot_bsr,
                        l1.boot_min_time_ms,
                    ));
                } else {
                    usb_io::log_write(
                        "L1: ps unknown (boot sig not run) — AT+PS=<0..159> then wait for L1 submit",
                    );
                }
            }
        }
    }
}

/// Advance `last_hit_us` so the next track capture is one period ahead of now
/// (without treating a just-finished L1 long-cap as a rate measurement).
#[cfg(feature = "bps-track")]
fn realign_dpll_now(dpll: &mut crate::dpll::FrameDpll, now_us: u64) {
    if dpll.n_hits == 0 {
        return;
    }
    let t = dpll.t_frame_us as u64;
    if t == 0 {
        return;
    }
    while dpll.last_hit_us.wrapping_add(t) < now_us {
        dpll.last_hit_us = dpll.last_hit_us.wrapping_add(t);
    }
    // One more frame ahead so we are not immediately late.
    dpll.last_hit_us = dpll.last_hit_us.wrapping_add(t);
}

/// Like [`realign_dpll_now`] but keeps the very next bootstrap when its
/// capture can still start at least `margin_us` from now. Used after a good
/// L1 so the next L1 capture takes the next frame instead of the one after.
#[cfg(feature = "bps-track")]
fn realign_dpll_next(dpll: &mut crate::dpll::FrameDpll, now_us: u64, margin_us: u64) {
    if dpll.n_hits == 0 {
        return;
    }
    let t = dpll.t_frame_us as u64;
    if t == 0 {
        return;
    }
    let lead = L1_CAPTURE_LEAD_US.max(dpll::CAPTURE_LEAD_US) + margin_us;
    while dpll.last_hit_us.wrapping_add(t) < now_us.wrapping_add(lead) {
        dpll.last_hit_us = dpll.last_hit_us.wrapping_add(t);
    }
}

/// Wait for a track slot, but hand back early (`true`) if Core 1 finishes an
/// L1 decode while at least [`L1_PICKUP_MIN_US`] remain. The caller skips the
/// track capture, takes the result, and can aim the next L1 capture at this
/// same bootstrap. A poll once per frame cost up to a frame per cycle.
#[cfg(feature = "bps-track")]
fn wait_until_or_l1_result(
    timer: &hal::Timer<hal::timer::CopyableTimer0>,
    deadline: u64,
    on_tick: impl FnMut(u64),
) -> bool {
    wait_ram(timer, deadline, true, on_tick)
}

/// 24 MHz TCXO on XIN. `pll_sys` 150 MHz, `pll_usb` 48 MHz.
/// `clk_ref` is the TCXO so the TIMER tick is 1 MHz.
/// `AT+LOG=3`: gap from the previous detected bootstrap to this one in raw
/// crystal ticks (no NCO, no phase steps), tagged with the capture kinds
/// (`T` = track, `L` = L1 long capture). `st` uses the leading-edge stamp
/// index, `pk` the correlation peak. Lets the two capture kinds be compared
/// before L1 captures are trusted as tracking hits.
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
fn log_bgap(
    prev: &mut Option<(u32, usize, usize, char)>,
    cyc: u32,
    stamp_index: usize,
    peak_index: usize,
    kind: char,
) {
    const TICKS_PER_SAMPLE: i64 = (board::SYS_CLOCK_HZ / board::WORK_RATE_HZ) as i64;
    if at_cmd::log_level() >= 3 {
        if let Some((pc, ps, pp, pk)) = *prev {
            let dc = cyc.wrapping_sub(pc) as i64;
            let st = dc + (stamp_index as i64 - ps as i64) * TICKS_PER_SAMPLE;
            let pkg = dc + (peak_index as i64 - pp as i64) * TICKS_PER_SAMPLE;
            usb_io::log_fmt(format_args!("bgap {}{} st={} pk={}", pk, kind, st, pkg));
        }
    }
    *prev = Some((cyc, stamp_index, peak_index, kind));
}

/// Fraction of the guard-interval CFO error taken per good L1.
#[cfg(feature = "bps-track")]
const CFO_TRACK_GAIN: f32 = 0.25;
/// Guard-interval peak below this is not trusted for CFO tracking.
#[cfg(feature = "bps-track")]
const CFO_TRACK_MIN_GI: f32 = 0.25;

/// CFO prior for the next decode.
///
/// The decode's own CFO is whatever the first decode after boot landed on:
/// the cold search steps in half carriers and nothing afterwards moved it, so
/// a boot could sit 60 Hz or more off (0.28 carrier at 32K, pilot coherence
/// 0.83 instead of ~0.98). The guard-interval correlation gives a fresh
/// fractional estimate every decode, steady to ~2.4 Hz, so the prior walks a
/// quarter of the way toward it each time.
///
/// A searched decode can report the guard-interval value of a whole-period
/// alias (thousands of Hz away). Anything half a carrier or more from the
/// decode's CFO is ignored.
#[cfg(feature = "bps-track")]
fn track_cfo(l1: &l1dec::L1Result) -> f32 {
    let cfo = l1.cfo_hz;
    if l1.fft_k == 0 || l1.gi_norm < CFO_TRACK_MIN_GI {
        return cfo;
    }
    let spacing = l1dec::SYSTEM_RATE_HZ as f32 / (l1.fft_k as f32 * 1024.0);
    let d = l1.gi_cfo_hz - cfo;
    if d.is_finite() && libm::fabsf(d) < 0.5 * spacing {
        cfo + CFO_TRACK_GAIN * d
    } else {
        cfo
    }
}

/// Watchdog scratch 0 while an overclocked boot has not yet proved itself.
#[cfg(feature = "sysclk-300")]
const OC_TRYING: u32 = 0x0C30_0A5A;
/// POWMAN `VREG.VSEL`: 0.55 V + 50 mV per step. 11 = 1.10 V (reset),
/// 14 = 1.25 V (within the RP2350's 1.30 V limit).
#[cfg(feature = "sysclk-300")]
const VREG_VSEL_1V25: u32 = 14;

/// Set the core regulator output. Same sequence as the SDK's
/// `vreg_set_voltage`: unlock the regulator interface, wait for any update to
/// finish, write `VSEL`, wait again, then let the rail settle. POWMAN writes
/// carry the 0x5AFE password in the top half.
#[cfg(feature = "sysclk-300")]
unsafe fn vreg_set_vsel(vsel: u32) {
    const POWMAN: usize = 0x4010_0000;
    const VREG_CTRL_SET: *mut u32 = (POWMAN + 0x2000 + 0x04) as *mut u32;
    const VREG: *mut u32 = (POWMAN + 0x0c) as *mut u32;
    const PASSWORD: u32 = 0x5afe_0000;
    const UNLOCK: u32 = 1 << 13;
    const UPDATE_IN_PROGRESS: u32 = 1 << 15;
    const VSEL_MASK: u32 = 0x1f << 4;
    core::ptr::write_volatile(VREG_CTRL_SET, PASSWORD | UNLOCK);
    let wait = || {
        let mut n = 0u32;
        while core::ptr::read_volatile(VREG) & UPDATE_IN_PROGRESS != 0 && n < 1_000_000 {
            n += 1;
        }
    };
    wait();
    let cur = core::ptr::read_volatile(VREG) & 0xffff & !UPDATE_IN_PROGRESS;
    core::ptr::write_volatile(VREG, PASSWORD | (cur & !VSEL_MASK) | ((vsel & 0x1f) << 4));
    wait();
    // Rail settle before the clock goes up (tens of ms at the boot clock).
    cortex_m::asm::delay(400_000);
}

/// The overclocked boot got as far as a running USB stack and tuner: stand
/// the boot guard down.
#[cfg(feature = "sysclk-300")]
fn overclock_boot_ok(watchdog: &mut hal::Watchdog) {
    watchdog.disable();
    watchdog.write_scratch(hal::watchdog::ScratchRegister::Scratch0, 0);
}

/// Scale the flash window's clock divider, sample delay, minimum deselect, and
/// CS setup/hold so their absolute timing stays within spec when clk_sys doubles
/// (150 → 300 MHz). The bootrom leaves `M0_TIMING` = 0x60007203 (CLKDIV 3,
/// RXDELAY 2, MIN_DESELECT 7, SELECT_HOLD 0, SELECT_SETUP 0); this writes
/// 0x6280e406 (CLKDIV 6, RXDELAY 4, MIN_DESELECT 14, SELECT_HOLD 1 [2 cyc = 6.67 ns],
/// SELECT_SETUP 1 [1.5 cyc = 5.0 ns ≥ W25Q128JV tSLCH]).
///
/// Runs from RAM: the register must not change under an XIP fetch, and this
/// function's own code would be one.
#[cfg(feature = "sysclk-300")]
#[link_section = ".data.ramfunc"]
#[inline(never)]
unsafe extern "C" fn qmi_m0_timing_for_2x_sysclk() {
    const M0_TIMING: *mut u32 = 0x400d_000c as *mut u32;
    let mut i = 0u32;
    while i < 256 {
        core::arch::asm!("nop");
        i += 1;
    }
    let t = core::ptr::read_volatile(M0_TIMING);
    let clkdiv = ((t & 0xff) * 2).min(0xff);
    let rxdelay = (((t >> 8) & 0x7) * 2).min(0x7);
    let min_desel = (((t >> 12) & 0x1f) * 2).min(0x1f);
    let sel_hold = ((((t >> 23) & 0x3) + 1) * 2 - 1).min(0x3);
    let sel_setup = 1u32;
    let keep = t & !(0xff | (0x7 << 8) | (0x1f << 12) | (0x3 << 23) | (0x1 << 25));
    core::ptr::write_volatile(
        M0_TIMING,
        keep | clkdiv | (rxdelay << 8) | (min_desel << 12) | (sel_hold << 23) | (sel_setup << 25),
    );
    i = 0;
    while i < 256 {
        core::arch::asm!("nop");
        i += 1;
    }
}

fn init_fab2_clocks(
    xosc: hal::pac::XOSC,
    clocks_dev: hal::pac::CLOCKS,
    pll_sys_dev: hal::pac::PLL_SYS,
    pll_usb_dev: hal::pac::PLL_USB,
    resets: &mut hal::pac::RESETS,
    watchdog: &mut hal::Watchdog,
) -> Result<ClocksManager, &'static str> {
    #[cfg(not(feature = "sysclk-300"))]
    const PLL_SYS: PLLConfig = PLLConfig {
        vco_freq: fugit::HertzU32::MHz(1500),
        refdiv: 2,
        post_div1: 5,
        post_div2: 2,
    };
    #[cfg(feature = "sysclk-300")]
    const PLL_SYS: PLLConfig = PLLConfig {
        vco_freq: fugit::HertzU32::MHz(1500),
        refdiv: 2,
        post_div1: 5,
        post_div2: 1,
    };
    const PLL_USB_48: PLLConfig = PLLConfig {
        vco_freq: fugit::HertzU32::MHz(1200),
        refdiv: 1,
        post_div1: 5,
        post_div2: 5,
    };

    start_xosc(&xosc)?;

    #[cfg(feature = "sysclk-300")]
    {
        use hal::watchdog::ScratchRegister::Scratch0;
        // Boot guard. The flag survives a watchdog reset but not a power
        // cycle. If the last overclocked boot never reached `overclock_boot_ok`
        // the watchdog brought us back here: go to BOOTSEL so a build without
        // the feature can be flashed without the button.
        if watchdog.read_scratch(Scratch0) == OC_TRYING {
            watchdog.write_scratch(Scratch0, 0);
            hal::reboot::reboot(
                hal::reboot::RebootKind::BootSel {
                    picoboot_disabled: false,
                    msd_disabled: false,
                },
                hal::reboot::RebootArch::Arm,
            );
        }
        watchdog.write_scratch(Scratch0, OC_TRYING);
        // clk_ref is still the ring oscillator here, so this runs long
        // (roughly 2x). It only has to fire eventually.
        watchdog.enable_tick_generation((board::XOSC_HZ / 1_000_000) as u16);
        // The HAL panics above 8.38 s (half the 24-bit load value).
        watchdog.start(fugit::MicrosDurationU32::secs(8));
        unsafe { vreg_set_vsel(VREG_VSEL_1V25) };
    }

    let mut clocks = ClocksManager::new(clocks_dev);
    let pll_sys = start_pll(pll_sys_dev, PLL_SYS, &mut clocks, resets)?;
    let pll_usb = start_pll(pll_usb_dev, PLL_USB_48, &mut clocks, resets)?;

    // The flash interface divides clk_sys. Halve its rate first so the flash
    // still sees 50 MHz and the same sample delay once clk_sys doubles.
    #[cfg(feature = "sysclk-300")]
    unsafe {
        qmi_m0_timing_for_2x_sysclk();
    }
    clocks
        .system_clock
        .configure_clock(&pll_sys, pll_sys.operating_frequency())
        .map_err(|_| "clk_sys")?;
    clocks
        .usb_clock
        .configure_clock(&pll_usb, pll_usb.operating_frequency())
        .map_err(|_| "clk_usb")?;
    clocks
        .adc_clock
        .configure_clock(&pll_usb, pll_usb.operating_frequency())
        .map_err(|_| "clk_adc")?;
    let peri_hz = clocks.system_clock.freq();
    clocks
        .peripheral_clock
        .configure_clock(&clocks.system_clock, peri_hz)
        .map_err(|_| "clk_peri")?;

    // PLL setup switches clk_ref back to ROSC. Point it at the TCXO, then
    // program the 1 µs tick (divider = XOSC frequency in MHz).
    let reg = unsafe { &*hal::pac::CLOCKS::ptr() };
    reg.clk_ref_div().write(|w| unsafe { w.int().bits(1) });
    reg.clk_ref_ctrl().modify(|_, w| w.src().xosc_clksrc());
    let mut spun = 0u32;
    while reg.clk_ref_selected().read().bits() != (1 << 2) {
        spun = spun.wrapping_add(1);
        if spun > 1_000_000 {
            return Err("clk_ref");
        }
    }
    watchdog.enable_tick_generation((board::XOSC_HZ / 1_000_000) as u16);

    // Dropping the PAC / PLL tokens does not clear the hardware.
    let _ = (xosc, pll_sys, pll_usb);
    Ok(clocks)
}

/// Both CTRL fields are 12-bit magic codes. One store has to carry both;
/// a range-only write leaves ENABLE as 0, latches BADWRITE, and stays off.
fn start_xosc(xosc: &hal::pac::XOSC) -> Result<(), &'static str> {
    const RANGE_10_30: u32 = 0xaa1;
    const EN_ENABLE: u32 = 0xfab;
    const CTRL_ENABLE_10_30: u32 = (EN_ENABLE << 12) | RANGE_10_30;
    /// SDK 1 ms startup count: `((Hz/kHz + 128) / 256)`.
    const STARTUP: u16 = (((board::XOSC_HZ / 1_000) + 128) / 256) as u16;

    xosc.startup().write(|w| unsafe { w.delay().bits(STARTUP) });
    xosc.status().write(|w| w.badwrite().clear_bit_by_one());
    xosc.ctrl().write(|w| unsafe { w.bits(CTRL_ENABLE_10_30) });

    let wrote = xosc.status().read();
    if wrote.badwrite().bit() {
        error!(
            "xosc ctrl write rejected ctrl={:08x} status={:08x}",
            xosc.ctrl().read().bits(),
            wrote.bits()
        );
        return Err("xosc badwrite");
    }
    for _ in 0..1000 {
        let st = xosc.status().read();
        if st.stable().bit()
            && st.enabled().bit()
            && st.freq_range().is_10_30mhz()
            && !st.badwrite().bit()
        {
            info!(
                "xosc ctrl={:08x} status={:08x}",
                xosc.ctrl().read().bits(),
                st.bits()
            );
            return Ok(());
        }
        cortex_m::asm::delay(5_000);
    }
    let st = xosc.status().read();
    error!(
        "xosc timeout ctrl={:08x} status={:08x} enabled={} stable={} badwrite={}",
        xosc.ctrl().read().bits(),
        st.bits(),
        st.enabled().bit() as u8,
        st.stable().bit() as u8,
        st.badwrite().bit() as u8
    );
    Err("xosc timeout")
}

fn start_pll<D: PhaseLockedLoopDevice>(
    dev: D,
    config: PLLConfig,
    clocks: &mut ClocksManager,
    resets: &mut hal::pac::RESETS,
) -> Result<PhaseLockedLoop<hal::pll::Locked, D>, &'static str> {
    nb::block!(clocks.system_clock.reset_source_await()).unwrap();
    nb::block!(clocks.reference_clock.reset_source_await()).unwrap();

    let disabled =
        PhaseLockedLoop::new(dev, board::XOSC_HZ.Hz(), config).map_err(|_| "pll config")?;
    let locking = disabled.initialize(resets);
    let mut token = None;
    for _ in 0..1000 {
        match locking.await_lock() {
            Ok(t) => {
                token = Some(t);
                break;
            }
            Err(nb::Error::WouldBlock) => cortex_m::asm::delay(5_000),
        }
    }
    let Some(token) = token else {
        return Err("pll lock timeout");
    };
    Ok(locking.get_locked(token))
}

/// D2 and D3 alternate. Clock init failed; RTT has the reason.
fn clock_fail<A: OutputPin, B: OutputPin>(a: &mut A, b: &mut B, why: &str) -> ! {
    error!("clock init failed: {}", why);
    loop {
        a.set_high().ok();
        b.set_low().ok();
        cortex_m::asm::delay(3_000_000);
        a.set_low().ok();
        b.set_high().ok();
        cortex_m::asm::delay(3_000_000);
    }
}

#[hal::entry]
fn main() -> ! {
    stack_guard::init_core0();
    info!("=== BPSTuner bring-up firmware ===");

    let mut pac = hal::pac::Peripherals::take().unwrap();
    #[cfg_attr(not(feature = "bps-track"), allow(unused_mut))]
    let mut core = cortex_m::Peripherals::take().unwrap();
    #[cfg(feature = "bps-track")]
    timebase::enable_cyccnt(&mut core.DCB, &mut core.DWT);

    // Bootrom may still have the watchdog armed. Clocks are not up yet.
    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    watchdog.disable();
    let last_fault = stack_guard::take_last_fault();
    if let Some((c, cfsr, hfsr)) = last_fault {
        warn!(
            "previous run ended in a HardFault on core {=u8}: CFSR={=u32:08x} HFSR={=u8:02x}",
            c, cfsr, hfsr
        );
    }
    stack_guard::remember_fault(last_fault);

    #[cfg_attr(not(feature = "bps-track"), allow(unused_mut))]
    let mut sio = Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    // D2 = GPIO25 (status), D3 = GPIO24 (ADC, later the PPS mirror).
    let mut led1 = pins.gpio25.into_push_pull_output();
    let mut led2 = pins.gpio24.into_push_pull_output();
    led1.set_drive_strength(OutputDriveStrength::TwelveMilliAmps);
    led2.set_drive_strength(OutputDriveStrength::TwelveMilliAmps);
    led1.set_low().ok();
    led2.set_low().ok();

    // GPI_DRV high = Hi-Z input buffer (U10 gate 2). PPS arm / AT+PPSDIFF drive
    // it low (50 Ω buffer, gate 1) unless AT+PPSHIZ=1 holds the Hi-Z buffer.
    // GPIO21/28 (NC) stay at reset. GPIO19 stays at reset unless `psram-tables`
    // claims it as QMI CS1 after the clocks are up.
    let mut buf_oe = GpiDrv {
        pin: pins.gpio27.into_push_pull_output(),
        force_hiz: false,
    };
    buf_oe.set_high().ok();

    // AD9283 PWRDWN is active-HIGH: drive LOW now so the ADC is running by the
    // time we capture (RP2350 erratum E9 — keep it defined early).
    let mut adc_pwrdwn = pins.gpio4.into_push_pull_output();
    adc_pwrdwn.set_low().ok();

    let _tun_gpio1 = pins.gpio2.into_pull_up_input();
    let _tun_gpio2 = pins.gpio3.into_pull_up_input();

    let clocks = match init_fab2_clocks(
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    ) {
        Ok(c) => c,
        Err(why) => clock_fail(&mut led1, &mut led2, why),
    };
    let sys_hz = clocks.system_clock.freq().to_Hz();
    info!(
        "clk_sys = {} Hz (target {}) usb = {} Hz",
        sys_hz,
        board::SYS_CLOCK_HZ,
        clocks.usb_clock.freq().to_Hz()
    );
    if sys_hz != board::SYS_CLOCK_HZ || clocks.usb_clock.freq().to_Hz() != board::USB_CLOCK_HZ {
        clock_fail(&mut led1, &mut led2, "clock freq");
    }

    #[cfg(all(feature = "bps-track", feature = "psram-tables"))]
    {
        // Pad reset enables the pulldown, which fights R11. QMI has to own CE#.
        let cs1 = pins
            .gpio19
            .into_pull_type::<hal::gpio::PullNone>()
            .into_function::<hal::gpio::FunctionXipCs1>();
        core::mem::forget(cs1);
        if let Err(why) = psram::install() {
            error!("psram tables: {}", why);
            loop {
                led1.set_high().ok();
                led2.set_low().ok();
                cortex_m::asm::delay(3_000_000);
                led1.set_low().ok();
                led2.set_high().ok();
                cortex_m::asm::delay(3_000_000);
            }
        }
    }

    let mut delay = Delay::new(core.SYST, sys_hz);

    // =====================================================================
    // Stage 1 — Si2141 register access
    // Y3 TCXO → U9 → tuner EXTCLK. Y1 is not fitted. Do not drive a clock GPIO.
    // =====================================================================
    info!(
        "[stage 1] Si2141 register access (EXTCLK {} Hz from TCXO)",
        board::TUNER_REF_HZ
    );
    let sda = pins.gpio0.reconfigure::<FunctionI2c, PullUp>();
    let scl = pins.gpio1.reconfigure::<FunctionI2c, PullUp>();
    let mut i2c = hal::i2c::I2C::i2c0(
        pac.I2C0,
        sda,
        scl,
        board::I2C_BAUD_HZ.Hz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );

    // Scan for the Si2141 at 0x60 (ADDR open); 0x0C/0x48 are ignored.
    let acks = i2c_scan(&mut i2c);

    // Both timers before USB so we can move clocks.usb_clock afterward.
    let timer = hal::Timer::new_timer1(pac.TIMER1, &mut pac.RESETS, &clocks);
    #[cfg(feature = "bps-track")]
    let timer0 = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    // Single USB-CDC before long Si2141 I²C (VID allowlisted for Crostini).
    #[cfg(feature = "usb-cdc")]
    {
        board::init_chip_serial();
        info!("[usb] chip SN={}", board::chip_serial());
        info!("[usb] init CDC (VID=0x2e8a PID=0x000a) + IRQ");
        usb_io::init(
            pac.USB,
            pac.USB_DPRAM,
            clocks.usb_clock,
            &mut pac.RESETS,
            sys_hz,
        );
        info!(
            "[usb] post-enum-spin configured={}",
            usb_io::is_configured()
        );
    }

    let mut tuner = Si2141::new(i2c, timer, board::I2C_ADDR_SI2141);

    let is_dac = |a: u8| a == board::I2C_ADDR_DAC || a == board::I2C_ADDR_DAC_BROADCAST;
    let mut candidates: heapless::Vec<u8, 16> = heapless::Vec::new();
    for &a in acks.iter().filter(|&&a| !is_dac(a)) {
        candidates.push(a).ok();
    }
    for a in [board::I2C_ADDR_SI2141, 0x60, 0x61, 0x63] {
        if !candidates.contains(&a) {
            candidates.push(a).ok();
        }
    }

    // Full Linux si2157_init for SI2141:
    //   POWER_UP → wake → PART_INFO → patch → EXIT → GET_REV → IEN
    const SI2141_FW: &[u8] = include_bytes!("../fw/dvb-tuner-si2141-a10-01.fw");

    let mut init_ok = false;
    for &a in &candidates {
        tuner.set_addr(a);
        info!("  init @ 0x{=u8:02x} ...", a);
        match tuner.read_status() {
            Ok(s) => info!("    status=0x{=u8:02x}", s),
            Err(e) => warn!("    status read failed: {}", e),
        }

        // Warm path: firmware already running and answers GET_REV with pn=41.
        // Re-applying properties in stage 2 is enough — cold POWER_UP from a
        // healthy 0x80 has been leaving GET_REV stuck at pn=128 (status fill).
        if tuner.last_status() == 0x80 {
            match tuner.get_rev() {
                Ok(rev) if rev.part == si2141::PART_SI2141 => {
                    info!(
                        "    warm GET_REV pn={=u8} cmp={=u8}.{=u8}.{=u8} — skip cold patch",
                        rev.part, rev.cmp_major, rev.cmp_minor, rev.cmp_build
                    );
                    let _ = tuner.enable_status_flags();
                    init_ok = true;
                    break;
                }
                Ok(rev) => warn!(
                    "    warm GET_REV junk pn={=u8} st=0x{=u8:02x} — cold re-init",
                    rev.part,
                    tuner.last_status()
                ),
                Err(e) => warn!(
                    "    warm GET_REV {} st=0x{=u8:02x} — cold re-init",
                    e,
                    tuner.last_status()
                ),
            }
        }
        if tuner.last_status() == 0xC0 {
            warn!("    sticky 0xC0 — POWER_UP/wake retries (power-cycle USB if this fails)");
        } else if tuner.last_status() == 0xFE {
            warn!("    sticky 0xFE (bootloader/not-ready) — POWER_UP/wake retries");
        }

        // 1) POWER_UP — ERR OK (Si2141 -EAGAIN); may need several tries from 0xFE
        info!("    [1/6] POWER_UP {}...", si2141::power_up_mode_label());
        if let Err(e) = tuner.power_up() {
            warn!("      fail: {} st=0x{=u8:02x}", e, tuner.last_status());
            continue;
        }
        info!("      ok st=0x{=u8:02x}", tuner.last_status());
        delay.delay_ms(20);

        // 2) wake — required (retries inside)
        info!("    [2/6] POWER_UP wake...");
        if let Err(e) = tuner.power_up_wake() {
            warn!("      fail: {} st=0x{=u8:02x}", e, tuner.last_status());
            warn!("      unplug/replug USB if status stays 0xFE/0xC0");
            continue;
        }
        info!("      ok st=0x{=u8:02x}", tuner.last_status());
        delay.delay_ms(20);

        // 3) PART_INFO (kernel always does this before patch)
        info!("    [3/6] PART_INFO...");
        match tuner.part_info() {
            Ok(pi) => info!(
                "      part={=u8} chiprev={=u8} rom_id=0x{=u8:02x} p={=u8}.{=u8} st=0x{=u8:02x}",
                pi.part,
                pi.chip_rev,
                pi.rom_id,
                pi.pmajor,
                pi.pminor,
                tuner.last_status()
            ),
            Err(e) => warn!(
                "      fail: {} st=0x{=u8:02x} (continuing to patch)",
                e,
                tuner.last_status()
            ),
        }

        // 4) patch (A10 alt image; required=false but helps EXIT on this part)
        info!(
            "    [4/6] load patch ({} bytes, {} chunks)...",
            SI2141_FW.len(),
            SI2141_FW.len() / 17
        );
        match tuner.load_firmware(SI2141_FW) {
            Ok(n) => info!("      ok {=u32} chunks", n),
            Err(e) => warn!(
                "      fail after partial: {} st=0x{=u8:02x} (ROM fallback)",
                e,
                tuner.last_status()
            ),
        }

        // 5) EXIT_BOOTLOADER
        info!("    [5/6] EXIT_BOOTLOADER...");
        match tuner.exit_bootloader() {
            Ok(()) => info!("      ok st=0x{=u8:02x}", tuner.last_status()),
            Err(e) => warn!(
                "      fail: {} st=0x{=u8:02x} (still GET_REV)",
                e,
                tuner.last_status()
            ),
        }
        delay.delay_ms(100);

        // 6) GET_REV — must see pn=41
        info!("    [6/6] GET_REV...");
        let mut ok_rev = false;
        for attempt in 0..12u8 {
            match tuner.get_rev() {
                Ok(rev) if rev.part == si2141::PART_SI2141 => {
                    info!(
                        "      pn={=u8} fw={=u8}.{=u8} patch={=u16} cmp={=u8}.{=u8}.{=u8} chiprev={=u8}",
                        rev.part,
                        rev.fw_major,
                        rev.fw_minor,
                        rev.patch,
                        rev.cmp_major,
                        rev.cmp_minor,
                        rev.cmp_build,
                        rev.chip_rev
                    );
                    ok_rev = true;
                    break;
                }
                Ok(rev) => warn!(
                    "      #{=u8} pn={=u8} st=0x{=u8:02x}",
                    attempt + 1,
                    rev.part,
                    tuner.last_status()
                ),
                Err(e) => warn!(
                    "      #{=u8} {} st=0x{=u8:02x}",
                    attempt + 1,
                    e,
                    tuner.last_status()
                ),
            }
            delay.delay_ms(50);
        }

        if ok_rev {
            match tuner.enable_status_flags() {
                Ok(()) => info!("    IEN flags ok"),
                Err(e) => warn!("    IEN flags: {}", e),
            }
            info!("    identified Si2141 — init stable");
            init_ok = true;
            break;
        }
    }

    if !init_ok {
        error!(
            "  Si2141 init failed (st=0x{=u8:02x}). Power-cycle board USB if sticky 0xC0.",
            tuner.last_status()
        );
        fatal(
            &mut delay,
            &mut led1,
            &mut led2,
            "Si2141 init failed",
            si2141::Error::I2c,
        );
    }

    // Optional PART_INFO after exit (non-fatal).
    match tuner.part_info() {
        Ok(pi) => info!(
            "  PART_INFO: part={=u8} chiprev={=u8} rom_id=0x{=u8:02x} p={=u8}.{=u8}",
            pi.part, pi.chip_rev, pi.rom_id, pi.pmajor, pi.pminor
        ),
        Err(e) => warn!(
            "  PART_INFO: {} (status=0x{=u8:02x})",
            e,
            tuner.last_status()
        ),
    }

    led1.set_high().ok();
    info!("[stage 1] OK — Si2141 stable (LED1 on)");

    // =====================================================================
    // Stage 2 — tune default RF (board::DEFAULT_RF_CHANNEL)
    // =====================================================================
    info!(
        "[stage 2] receive setup: RF{} {} Hz, LIF {} kHz, DVBT-6MHz filter, LIF (not ZIF), internal AGC",
        board::DEFAULT_RF_CHANNEL,
        board::DEFAULT_CENTER_HZ,
        board::LIF_HZ / 1000
    );
    // Log each critical SET so we see which property first hits ERR/stale.
    info!("  SET DTV_MODE / IF_PORT / LIF_FREQ / ZIF / LIF_OUT + TUNE ...");
    let tune_result = tuner.tune_atsc_lif(board::DEFAULT_CENTER_HZ, (board::LIF_HZ / 1000) as u16);
    match tune_result {
        Ok(()) => info!(
            "[stage 2] OK — props stuck + LO reports freq (st=0x{=u8:02x})",
            tuner.last_status()
        ),
        Err(e) => {
            warn!(
                "[stage 2] tune/config failed: {} (st=0x{=u8:02x})",
                e,
                tuner.last_status()
            );
            warn!("  0xCE = property did not stick; 0xCF = TUNER_STATUS freq still 0; 0xC0 = sticky ERR");
            if tuner.last_status() & 0x40 != 0 {
                warn!(
                    "  *** sticky ERR (0xC0) — unplug/replug board USB, then cargo run again ***"
                );
            }
        }
    }
    // Always print property readback — this is the truth for "is receive set up?"
    let mut receive_ok = true;
    match tuner.get_property(0x0703) {
        Ok(v) => {
            let ok = v == 0x0026;
            receive_ok &= ok;
            info!(
                "  GET DTV_MODE=0x{=u16:04x} (want 0x0026 DVBT|6MHz) {}",
                v,
                if ok { "OK" } else { "BAD" }
            );
        }
        Err(e) => {
            receive_ok = false;
            warn!("  GET DTV_MODE failed: {}", e);
        }
    }
    match tuner.get_property(0x0706) {
        Ok(v) => {
            let want = (board::LIF_HZ / 1000) as u16;
            let ok = v == want;
            receive_ok &= ok;
            info!(
                "  GET DTV_LIF_FREQ={} kHz (want {}) {}",
                v,
                want,
                if ok {
                    "OK"
                } else {
                    "BAD — still default/ZIF path?"
                }
            );
        }
        Err(e) => {
            receive_ok = false;
            warn!("  GET DTV_LIF_FREQ failed: {}", e);
        }
    }
    match tuner.get_property(0x0710) {
        Ok(v) => {
            // bit2 = DVBT: 0=LIF, 1=ZIF. High bits may be reserved (reads 0x80xx).
            let dvbt_lif = (v & (1 << 2)) == 0;
            info!(
                "  GET DTV_INTERNAL_ZIF=0x{=u16:04x} (DVBT LIF={}) {}",
                v,
                dvbt_lif,
                if dvbt_lif {
                    "OK"
                } else {
                    "WARN — DVBT still ZIF"
                }
            );
        }
        Err(e) => warn!("  GET DTV_INTERNAL_ZIF failed: {}", e),
    }
    match tuner.get_property(0x0707) {
        Ok(v) => info!(
            "  GET DTV_LIF_OUT=0x{=u16:04x} (amp={} offset={})",
            v,
            v >> 8,
            v & 0xFF
        ),
        Err(e) => warn!("  GET DTV_LIF_OUT failed: {}", e),
    }

    delay.delay_ms(200);
    // Raw dump once — layout must match Silabs L1 (freq at bytes 3..6 after status).
    if let Ok((raw, st)) = tuner.tuner_status_raw() {
        info!(
            "  STATUS raw st=0x{=u8:02x} [{=u8:02x} {=u8:02x} {=u8:02x} {=u8:02x} {=u8:02x} {=u8:02x} {=u8:02x} {=u8:02x} {=u8:02x} {=u8:02x} {=u8:02x}]",
            st,
            raw[0],
            raw[1],
            raw[2],
            raw[3],
            raw[4],
            raw[5],
            raw[6],
            raw[7],
            raw[8],
            raw[9],
            raw[10]
        );
    }
    let mut lo_ok = false;
    for i in 0..4u8 {
        match tuner.tuner_status() {
            Ok(st) => {
                if st.freq_hz > 0 {
                    lo_ok = true;
                }
                info!(
                    "  STATUS[{=u8}]: rssi={=i8} dB freq={=u32} Hz mode={} tc={} vco={=i16} st=0x{=u8:02x}",
                    i,
                    st.rssi,
                    st.freq_hz,
                    if st.mode == 0 { "DTV" } else { "ATV" },
                    st.tc_done,
                    st.vco_code,
                    st.status
                );
            }
            Err(e) => warn!("  STATUS[{=u8}]: {}", i, e),
        }
        delay.delay_ms(80);
    }
    if !receive_ok || !lo_ok {
        warn!(
            "[stage 2] receive path NOT ready (props_ok={} lo_ok={}) — ADC/bootstrap may be noise-only",
            receive_ok, lo_ok
        );
    } else {
        info!("[stage 2] receive path configured (props + LO freq non-zero)");
        info!("  note: rssi=0 can still mean no OTA; LO lock is the digital proof");
    }

    // =====================================================================
    // Stage 3 — AD9283 capture via PIO + DMA
    // =====================================================================
    info!(
        "[stage 3] AD9283 capture @ {} Msps",
        board::ADC_SAMPLE_HZ / 1_000_000
    );

    // Route ADC clock + data pins to PIO0.
    // ENCODE (GPIO5, through R27) is a free-running 25 MHz square wave next to
    // RF/IF — known spur source (detect.rs: 175 MHz on ch7, etc.). Softest pad
    // drive + slow slew cuts edge radiation; AD9283 still only needs CMOS swing.
    // Data bus is GPIO6–13 (inputs, default drive).
    let mut clk_pin = pins.gpio5.into_function::<FunctionPio0>();
    clk_pin.set_drive_strength(OutputDriveStrength::TwoMilliAmps);
    clk_pin.set_slew_rate(OutputSlewRate::Slow);
    let _clk_pin = clk_pin;
    let _d0 = pins.gpio6.into_function::<FunctionPio0>();
    let _d1 = pins.gpio7.into_function::<FunctionPio0>();
    let _d2 = pins.gpio8.into_function::<FunctionPio0>();
    let _d3 = pins.gpio9.into_function::<FunctionPio0>();
    let _d4 = pins.gpio10.into_function::<FunctionPio0>();
    let _d5 = pins.gpio11.into_function::<FunctionPio0>();
    let _d6 = pins.gpio12.into_function::<FunctionPio0>();
    let _d7 = pins.gpio13.into_function::<FunctionPio0>();

    let (pio0, sm0, sm1, _sm2, _sm3) = pac.PIO0.split(&mut pac.RESETS);
    let dma = pac.DMA.split(&mut pac.RESETS);
    let mut adc = AdcCapture::new(pio0, sm0, sm1, dma.ch0);

    // DMA capture buffer. Classic stage-4 uses a complex scratch; iq-dump and
    // bps-track mix word-by-word (no large float buffer).
    let cap_buf = cortex_m::singleton!(: [u32; CAPTURE_WORDS] = [0u32; CAPTURE_WORDS]).unwrap();
    #[cfg(not(feature = "bps-track"))]
    let cplx = cortex_m::singleton!(:
        [Complex32; CAPTURE_WORDS] = [Complex32 { re: 0.0, im: 0.0 }; CAPTURE_WORDS]
    )
    .unwrap();

    // TIMER0 created early (before USB); reuse for DPLL / track scheduling.
    #[cfg(feature = "bps-track")]
    let timer = timer0;

    #[cfg(feature = "usb-cdc")]
    {
        usb_io::spin_ms(&mut delay, 50);
        info!("[usb] pre-capture configured={}", usb_io::is_configured());
    }
    #[cfg(feature = "sysclk-300")]
    overclock_boot_ok(&mut watchdog);

    let mut cap_buf: &'static mut [u32] = &mut cap_buf[..];
    cap_buf = adc.capture(cap_buf);
    let mut stats = detect::adc_stats(cap_buf);
    info!(
        "  ADC stats: min={=u8} max={=u8} pp={=u8} mean={=u32}/256 n={=u32} rail={=u32} ({=f32}) toggling={=bool}",
        stats.min,
        stats.max,
        stats.peak_to_peak(),
        stats.mean_x256,
        stats.n,
        stats.n_rail,
        stats.rail_fraction(),
        stats.toggling
    );
    if !stats.toggling {
        fatal(
            &mut delay,
            &mut led1,
            &mut led2,
            "ADC bus stuck (no toggling)",
            si2141::Error::CtsTimeout,
        );
    }
    // Strong OTA can rail the AD9283 — back off LIF amp (do not force AGC max).
    // Default amp is already 16; step further if still hot.
    let mut lif_amp = si2141::DTV_LIF_OUT_AMP_DEFAULT;
    if stats.saturating() {
        warn!(
            "  ADC hot (pp={=u8} rail={=f32}) — lower DTV_LIF_OUT amp, re-capture",
            stats.peak_to_peak(),
            stats.rail_fraction()
        );
        let _ = tuner.agc_override_max(false);
        for amp in [12u16, 8] {
            if let Err(e) = tuner.set_lif_amp(amp) {
                warn!("  set_lif_amp={=u16} failed: {}", amp, e);
                continue;
            }
            lif_amp = amp;
            delay.delay_ms(60);
            cap_buf = adc.capture(cap_buf);
            stats = detect::adc_stats(cap_buf);
            info!(
                "  ADC amp={=u16}: min={=u8} max={=u8} pp={=u8} rail={=f32}",
                amp,
                stats.min,
                stats.max,
                stats.peak_to_peak(),
                stats.rail_fraction()
            );
            if !stats.saturating() {
                break;
            }
        }
    } else if stats.peak_to_peak() < 16 {
        // Quiet IF only: open AGC once. Do not leave force-max on for strong OTA.
        warn!("  ADC swing is small (pp<16) — brief AGC max, then release");
        if let Err(e) = tuner.agc_override_max(true) {
            warn!("  AGC_OVERRIDE failed: {}", e);
        } else {
            delay.delay_ms(50);
            cap_buf = adc.capture(cap_buf);
            stats = detect::adc_stats(cap_buf);
            info!(
                "  ADC after AGC max: min={=u8} max={=u8} pp={=u8}",
                stats.min,
                stats.max,
                stats.peak_to_peak()
            );
            let _ = tuner.agc_override_max(false);
        }
        if stats.peak_to_peak() < 16 {
            warn!("  still small — check antenna/RF, LIF coupling (C17/C18), J4");
        }
    }
    led2.set_high().ok();
    info!(
        "[stage 3] OK — ADC alive (LED2 on) lif_amp={=u16} pp={=u8}",
        lif_amp,
        stats.peak_to_peak()
    );
    #[cfg(feature = "usb-cdc")]
    usb_io::log_fmt(format_args!(
        "ADC ready amp={} pp={}",
        lif_amp,
        stats.peak_to_peak()
    ));


    // =====================================================================
    // iq-dump: wait for *early* bootstrap, then dump complex sc16 over RTT
    // =====================================================================

    // =====================================================================
    // Stage 4a — continuous preamble TRACK + DPLL (`bps-track`)
    // Core0: capture / bootstrap / timebase / schedule
    // Core1: L1 OFDM+LDPC (async mailbox)
    // =====================================================================
    #[cfg(feature = "bps-track")]
    {
        // Spawn Core1 L1 worker once.
        {
            let mut mc = Multicore::new(&mut pac.PSM, &mut pac.PPB, &mut sio.fifo);
            let cores = mc.cores();
            let core1 = &mut cores[1];
            match core1.spawn(core1_stack(), l1_ipc::core1_main) {
                Ok(()) => info!("[bps-track] Core1 L1 worker spawned"),
                Err(_) => {
                    error!("[bps-track] Core1 spawn failed — L1 disabled");
                    loop {
                        cortex_m::asm::wfi();
                    }
                }
            }
        }

        info!(
            "[bps-track] dual-core: track n={} L1 n={} @ {} Msps, th={} lock_th={} T_seed={} us",
            CAPTURE_WORDS,
            l1_ipc::L1_CAP_WORDS,
            board::WORK_RATE_HZ / 1_000_000,
            detect::DETECT_THRESHOLD,
            TRACK_LOCK_MET,
            dpll::NOMINAL_FRAME_US as u32
        );
        info!(
            "  schedule lead={} us; miss_reacq={}; partner spacing {}±{}; T_air learned per station",
            dpll::CAPTURE_LEAD_US,
            TRACK_MISS_REACQ,
            detect::SYM01_SPACING,
            detect::SPACING_TOL
        );

        // Core0 track reuses stage-3 cap_buf. L1 uses l1_ipc::CAP_L1 (320k).
        // `lif_amp` continues from stage-3 (default 16; track adapts ±STEP).
        let mut track_buf: &'static mut [u32] = cap_buf;
        let mut last_gain_adj_us: u64 = 0;

        // J3 → GPIO26 stays an SIO input so the level read works. PIO1 SM2
        // samples it with `jmp pin` (pad input, not FUNCSEL). Configure the
        // pad before the capture SM starts.
        #[cfg(feature = "usb-cdc")]
        let mut sync_in = pins.gpio26.into_floating_input();

        // PIO1: SM0 → GPIO29 PPS (J2 via MCP1416), SM1 → GPIO24 D3 (same pulse),
        // SM2+SM3 → GPIO26 dual-interleaved rising-edge latch. GPIO19 is PSRAM CS. Do not claim it.
        let _pps_pin = pins.gpio29.into_function::<FunctionPio1>();
        let _led2_pps = led2.into_function::<FunctionPio1>();
        let (pio1, sm0_pps, sm1_led, sm2_cap, sm3_cap) = pac.PIO1.split(&mut pac.RESETS);
        let (mut pps, pps_in) = pps_pio::PpsOut::new(
            pio1, sm0_pps, sm1_led, sm2_cap, sm3_cap, dma.ch1, dma.ch2,
        );
        #[cfg(feature = "usb-cdc")]
        let mut pps_in = pps_in;
        #[cfg(not(feature = "usb-cdc"))]
        let _pps_in = pps_in;
        info!(
            "  PPS+LED: PIO1 SM0→GPIO{} SM1→GPIO{} pulse={} ms (after first L1)",
            board::PIN_PPS_OUT,
            board::PIN_LED2,
            pps_pio::PULSE_MS
        );

        // GPI_DRV low = 50 Ω buffer on J3.
        #[cfg(feature = "usb-cdc")]
        let mut pps_diff = pps_diff::PpsDiff::new();
        #[cfg(feature = "usb-cdc")]
        info!(
            "  PPSDIFF: GPIO{} (J3) PIO1 SM2 latch vs TAI second (AT+PPSDIFF=1)",
            board::PIN_SYNC_IN
        );

        let mut dpll = dpll::FrameDpll::new();
        dpll.cal_delay_ns = timebase::CAL_DELAY_NS;
        let mut tb = timebase::Timebase::new();
        #[cfg(feature = "usb-cdc")]
        let mut at_st = AtStatus::new(board::DEFAULT_CENTER_HZ);
        #[cfg(feature = "usb-cdc")]
        let mut pending_retune_hz: Option<u32> = None;
        #[cfg(feature = "usb-cdc")]
        let mut pending_standby = false;
        #[cfg(feature = "usb-cdc")]
        let mut pending_l1_kick = false;
        #[cfg(feature = "usb-cdc")]
        let mut in_standby = false;
        #[cfg(feature = "usb-cdc")]
        let mut force_rehunt = false;
        let mut frame_i: u32 = 0;
        // Written before first read in hunt/relock paths; silence unused_assignments.
        #[allow(unused_assignments)]
        let mut n_hit: u32 = 0;
        // Hits since the last double-miss (not lifetime n_hit).
        // One of these is enough to arm an L1 campaign.
        #[allow(unused_assignments)]
        let mut n_stable_hits: u32 = 0;
        let mut n_miss: u32 = 0;
        let mut consec_miss: u32 = 0;
        #[allow(unused_assignments)]
        let mut locked = false;
        // After an exhausted L1 campaign: back off before the next one.
        let mut l1_cooldown = false;
        // `AT+LOG=3` bootstrap-gap diagnostic: (CYCCNT at capture start,
        // stamp index, peak index, capture kind) of the last detected bootstrap.
        #[cfg(feature = "usb-cdc")]
        let mut bgap_prev: Option<(u32, usize, usize, char)> = None;
        #[allow(unused_assignments)]
        let mut lock_hold_start_us: Option<u64> = None;
        let mut last_cfo_hz: Option<f32> = None;
        // A2: learned `cfo_pilot − cfo_boot` for cold seed correction.
        let mut cfo_bias_hz: f32 = 0.0;
        let mut cfo_bias_valid: bool = false;
        // Bootstrap coarse CFO frozen at last L1 job submit (bias learning).
        let mut last_job_boot_cfo: f32 = f32::NAN;
        let mut n_l1_ok: u32 = 0;
        // Median of CFO-implied ppb (shared TCXO). Cleared on retune.
        let mut cfo_ppb = timebase::PpbMedian::new();
        // Slow partner-spacing reference (samples). ±1 per hit tracks the median.
        let mut spacing_ref: i32 = detect::SYM01_SPACING as i32;
        let mut spacing_n: u32 = 0;
        // Async L1 campaign state (Core0 does not block on decode).
        let mut l1_try: u32 = 0;
        let mut l1_job_seq: u32 = 0;
        // Jobs numbered below this were submitted before the last retune.
        // Their results describe the previous station and are dropped.
        #[cfg_attr(not(feature = "usb-cdc"), allow(unused_mut))]
        let mut l1_job_floor: u32 = 0;
        // Last frame length logged from L1-Basic (log on change only).
        #[cfg(feature = "usb-cdc")]
        let mut last_frame = l1dec::FrameLength::default();
        // Samples the leading edge walked back from the argmax on the job in flight.
        let mut pending_l1_lead: usize = 0;
        let mut l1_campaign_active = false;
        let mut l1_pending = false; // job submitted, awaiting Core1
                                    // 1 Hz status (bootstraps + jitter); last L1 discipline residual.
        let mut last_raw_off_ns: i64 = 0;
        let mut sec_hits: u32 = 0;
        // Track slots and hits since the last lock, for the wrong-period guard.
        let (mut lock_slots, mut lock_hits): (u32, u32) = (0, 0);
        let mut sec_miss: u32 = 0;
        let mut sec_err_abs_sum: f32 = 0.0;
        let mut sec_err_n: u32 = 0;
        let mut l1_fail_streak: u32 = 0;
        // Auto PS. Manual AT+PS= (at_st.ps_hint) wins at submit and is not cleared here.
        let mut ps_auto = PsAuto::new(board::DEFAULT_CENTER_HZ);
        let mut last_status_us: u64 = timer.get_counter().ticks();
        let mut last_p0: usize;
        let mut last_met: f32;
        #[cfg(feature = "usb-cdc")]
        let mut last_pom: f32;
        let mut last_partner_d: i32;
        // Holdover / L1 taxonomy.
        let mut last_l1_ok_us: Option<u64> = None;
        let mut n_gi_fail: u32 = 0;
        let mut n_l1b_fail: u32 = 0;
        let mut n_l1d_fail: u32 = 0;
        let mut last_boot_fll_step: i32 = 0;

        // ---- initial hunt ----
        // Long CAP_L1 finds the first boot (late p0 OK). After that, period
        // learn uses the short track buffer: CAP_L1 detect is so slow that
        // free-run undersamples the air frame (e.g. true T≈250 ms measured as
        // 416 ms twice and locked into 1/3 track thrash).
        info!(
            "[bps-track] hunting for strong bootstrap (met≥{})…",
            TRACK_LOCK_MET
        );
        #[cfg(feature = "usb-cdc")]
        usb_io::log_write("hunt: waiting for strong bootstrap");
        loop {
            // After first hit: **scheduled long CAP** until period is armed.
            // Short 2.5 ms buffers often see only one CP of the pair (peak=0.8
            // d=0) so detected=false forever while schedule "waits" on junk.
            // Long CAP_L1 fits both CPs; timing still comes from provisional T.
            let learning = dpll.n_hits > 0 && !dpll.schedule_ready();
            if learning {
                let now = timer.get_counter().ticks();
                if let Some(start) = dpll.learning_capture_start_after(now) {
                    if start > now.wrapping_add(100) {
                        #[cfg(feature = "usb-cdc")]
                        if frame_i % 10 == 0 {
                            usb_io::log_fmt(format_args!(
                                "sched wait {}ms (Tms={:.1} n_period={})",
                                start.wrapping_sub(now) / 1000,
                                dpll.t_frame_us / 1000.0,
                                dpll.n_period
                            ));
                        }
                        wait_until_us(&timer, start, |now_us| {
                            #[cfg(feature = "usb-cdc")]
                            service_pps_diff(&mut pps_in, &mut pps_diff, &mut tb, now_us, &mut buf_oe);
                            #[cfg(not(feature = "usb-cdc"))]
                            let _ = now_us;
                        });
                    }
                }
            }
            let t_cap0 = timer.get_counter().ticks();
            // Always long CAP in hunt (first find + period learn). Short track
            // buffer is only for post-LOCK tracking.
            let (s, det) = {
                let Some(l1cap) = l1_ipc::cap_l1_mut() else {
                    delay.delay_ms(1);
                    continue;
                };
                let l1cap = adc.capture(l1cap);
                let s = detect::adc_stats(l1cap);
                if !s.energy_ok() {
                    #[cfg(feature = "usb-cdc")]
                    {
                        let _ = usb_idle_between(
                            &mut delay,
                            if learning { 1 } else { 20 },
                            &mut at_st,
                            &mut dpll,
                            &tb,
                            &mut pending_retune_hz,
                            &mut pending_standby,
                            &mut pending_l1_kick,
                            &mut pps_in,
                            &mut pps_diff,
                            &mut sync_in,
                            &mut buf_oe,
                            pps.oe_on(),
                        );
                        if pending_standby {
                            pending_standby = false;
                            enter_rf_standby(&mut tuner, &mut adc_pwrdwn, &mut at_st);
                            in_standby = true;
                        }
                        if let Some(hz) = pending_retune_hz.take() {
                            let from_sb = in_standby;
                            (track_buf, lif_amp) = retune_si2141(
                                &mut tuner,
                                &mut adc_pwrdwn,
                                &mut adc,
                                track_buf,
                                &mut delay,
                                &mut at_st,
                                hz,
                                from_sb,
                                "initial hunt",
                            );
                            ps_auto.on_rf(hz);
                            in_standby = false;
                            reset_track_after_retune(&mut dpll);
                            l1_job_floor = l1_job_seq.wrapping_add(1);
                            tb.clear_l1_gate();
                            reset_rate_obs(&mut cfo_ppb, &mut spacing_ref, &mut spacing_n);
                            n_hit = 0;
                            n_stable_hits = 0;
                        }
                    }
                    #[cfg(not(feature = "usb-cdc"))]
                    delay.delay_ms(if learning { 1 } else { 20 });
                    continue;
                }
                let det = detect::detect_bootstrap_words(l1cap);
                if det.detected && det.peak_metric >= TRACK_LOCK_MET {
                    try_apply_boot_sig(&mut dpll, l1cap, det.p0_idx);
                }
                (s, det)
            };
            if det.detected && det.peak_metric >= TRACK_LOCK_MET {
                let t_p0 = t_cap0.wrapping_add(
                    (det.p0_idx as u64 * 1_000_000u64) / (board::WORK_RATE_HZ as u64),
                );
                let gap_us = if dpll.n_hits > 0 {
                    t_p0.wrapping_sub(dpll.last_hit_us) as i64
                } else {
                    -1
                };
                let period_us = dpll.on_hit(t_p0);
                n_hit = n_hit.wrapping_add(1).max(1);
                n_stable_hits = n_stable_hits.wrapping_add(1).max(1);
                lock_hold_start_us = Some(t_p0);
                last_p0 = det.p0_idx;
                last_met = det.peak_metric;
                #[cfg(feature = "usb-cdc")]
                {
                    last_pom = det.peak_over_mean;
                }
                last_partner_d = det.partner_delta;
                // Free-run until a real inter-bootstrap gap arms the schedule.
                // Never leave hunt on a single hit + cold 246 ms seed.
                if dpll.schedule_ready() {
                    locked = true;
                    info!(
                        "  LOCK p0={=usize} met={=f32} partner_d={=i32} pp={=u8} T_frame_us={=f32} hits={=u32}",
                        det.p0_idx,
                        det.peak_metric,
                        det.partner_delta,
                        s.peak_to_peak(),
                        dpll.t_frame_us,
                        n_hit
                    );
                    #[cfg(feature = "usb-cdc")]
                    usb_io::log_fmt(format_args!(
                        "LOCK p0={} met={} p/m={} T_frame_ms={:.3} hits={}",
                        det.p0_idx,
                        det.peak_metric,
                        det.peak_over_mean,
                        dpll.t_frame_us / 1000.0,
                        n_hit
                    ));
                    break;
                }
                info!(
                    "  hunt hit p0={=usize} met={=f32} period_us={=f32} rej={=u32} gap_us={=i64}",
                    det.p0_idx,
                    det.peak_metric,
                    period_us.unwrap_or(f32::NAN),
                    dpll.n_rejected,
                    gap_us
                );
                #[cfg(feature = "usb-cdc")]
                usb_io::log_fmt(format_args!(
                    "hunt hit p0={} met={} p/m={} gap_ms={:.1} Tacc_us={} (hits={} rej={} n_period={} Tms={:.1} tmin={}..{} ready={})",
                    det.p0_idx,
                    det.peak_metric,
                    det.peak_over_mean,
                    gap_us as f32 / 1000.0,
                    period_us.map(|p| p as i64).unwrap_or(-1),
                    n_hit,
                    dpll.n_rejected,
                    dpll.n_period,
                    dpll.t_frame_us / 1000.0,
                    dpll.min_time_us / 1000,
                    dpll.min_time_hi_us / 1000,
                    dpll.schedule_ready() as u8
                ));
                // Next loop iteration waits on schedule (no idle).
                continue;
            }
            // Pre-lock: log every hunt attempt (short cadence). Ring only;
            // flush on the idle window below.
            info!(
                "  hunt n={=u32} peak={=f32} @ {=usize} partner_d={=i32} pp={=u8}",
                frame_i,
                det.peak_metric,
                det.peak_index,
                det.partner_delta,
                s.peak_to_peak()
            );
            #[cfg(feature = "usb-cdc")]
            if frame_i % 5 == 0 {
                let tag = if learning { "sched" } else { "long" };
                usb_io::log_fmt(format_args!(
                    "hunt n={frame_i} {tag} peak={} @ {} d={} pp={}",
                    det.peak_metric,
                    det.peak_index,
                    det.partner_delta,
                    s.peak_to_peak()
                ));
            }
            frame_i = frame_i.wrapping_add(1);
            // Free-run long CAP: 100 ms idle. Scheduled learn: no idle (period wait above).
            let hunt_idle_ms: u32 = if learning { 0 } else { 100 };
            #[cfg(feature = "usb-cdc")]
            {
                service_pps_diff(
                    &mut pps_in,
                    &mut pps_diff,
                    &mut tb,
                    timer.get_counter().ticks(),
                    &mut buf_oe,
                );
                let _ = usb_idle_between(
                    &mut delay,
                    hunt_idle_ms,
                    &mut at_st,
                    &mut dpll,
                    &tb,
                    &mut pending_retune_hz,
                    &mut pending_standby,
                    &mut pending_l1_kick,
                    &mut pps_in,
                    &mut pps_diff,
                    &mut sync_in,
                    &mut buf_oe,
                    pps.oe_on(),
                );
                if pending_standby {
                    pending_standby = false;
                    enter_rf_standby(&mut tuner, &mut adc_pwrdwn, &mut at_st);
                    in_standby = true;
                }
                if let Some(hz) = pending_retune_hz.take() {
                    let from_sb = in_standby;
                    (track_buf, lif_amp) = retune_si2141(
                        &mut tuner,
                        &mut adc_pwrdwn,
                        &mut adc,
                        track_buf,
                        &mut delay,
                        &mut at_st,
                        hz,
                        from_sb,
                        "initial hunt",
                    );
                    ps_auto.on_rf(hz);
                    in_standby = false;
                    reset_track_after_retune(&mut dpll);
                    l1_job_floor = l1_job_seq.wrapping_add(1);
                    tb.clear_l1_gate();
                    reset_rate_obs(&mut cfo_ppb, &mut spacing_ref, &mut spacing_n);
                    n_hit = 0;
                    n_stable_hits = 0;
                }
            }
            #[cfg(not(feature = "usb-cdc"))]
            delay.delay_ms(hunt_idle_ms);
        }

        // ---- steady track on Core0; L1 on Core1 ----
        frame_i = 0;
        #[cfg(feature = "usb-cdc")]
        {
            at_st.mode = at_cmd::OpMode::Track;
        }
        loop {
            // --- Idle between bootstraps: pump USB + apply AT ---
            #[cfg(feature = "usb-cdc")]
            {
                let mut rehunt = false;
                usb_io::service();
                while let Some(line) = usb_io::take_line() {
                    let effect = handle_at(
                        line.as_str(),
                        &mut at_st,
                        &mut dpll,
                        &tb,
                        &mut pending_retune_hz,
                        &mut pps_in,
                        &mut pps_diff,
                        &mut sync_in,
                        &mut buf_oe,
                        pps.oe_on(),
                    );
                    apply_at_effect(
                        effect,
                        &mut delay,
                        &mut rehunt,
                        &mut pending_standby,
                        &mut pending_l1_kick,
                    );
                    usb_io::service();
                }
                if rehunt {
                    force_rehunt = true;
                }
                if let Some((on, add)) = tb.service_free_run() {
                    if on {
                        usb_io::log_fmt(format_args!(
                            "FREERUN on: steering stopped, ppb={} (step rate {:+} folded in)",
                            tb.ppb, add
                        ));
                    } else {
                        usb_io::log_fmt(format_args!("FREERUN off: steering resumed, ppb={}", tb.ppb));
                    }
                }
                if pending_standby {
                    pending_standby = false;
                    enter_rf_standby(&mut tuner, &mut adc_pwrdwn, &mut at_st);
                    in_standby = true;
                    locked = false;
                    l1_campaign_active = false;
                    l1_pending = false;
                    l1_cooldown = false;
                    n_stable_hits = 0;
                }
                // AT+PS=… : drop L1 cooldown so the new hint is used on the next try.
                if pending_l1_kick {
                    pending_l1_kick = false;
                    l1_cooldown = false;
                    l1_campaign_active = true;
                    l1_try = 0;
                    l1_fail_streak = 0;
                    if locked {
                        n_stable_hits = L1_AFTER_HITS;
                        consec_miss = 0;
                    }
                    usb_io::log_fmt(format_args!(
                        "L1 campaign kick (ps_hint={:?})",
                        at_st.ps_hint
                    ));
                }
                // Apply retune only in this idle gap (never mid-capture).
                if let Some(hz) = pending_retune_hz.take() {
                    let from_sb = in_standby;
                    (track_buf, lif_amp) = retune_si2141(
                        &mut tuner,
                        &mut adc_pwrdwn,
                        &mut adc,
                        track_buf,
                        &mut delay,
                        &mut at_st,
                        hz,
                        from_sb,
                        "track",
                    );
                    ps_auto.on_rf(hz);
                    in_standby = false;
                    // Reset track products that are channel-specific.
                    locked = false;
                    consec_miss = TRACK_MISS_REACQ;
                    n_l1_ok = 0;
                    l1_campaign_active = false;
                    l1_pending = false;
                    l1_cooldown = false;
                    last_cfo_hz = None;
                    // Bias is station/LO structure — wipe on retune (new RF).
                    cfo_bias_hz = 0.0;
                    cfo_bias_valid = false;
                    last_job_boot_cfo = f32::NAN;
                    last_l1_ok_us = None;
                    at_st.last_bsid = None;
                    at_st.n_l1_ok = 0;
                    at_st.n_boot_hits = 0;
                    n_hit = 0;
                    n_stable_hits = 0;
                    reset_track_after_retune(&mut dpll);
                    l1_job_floor = l1_job_seq.wrapping_add(1);
                    tb.clear_l1_gate();
                    reset_rate_obs(&mut cfo_ppb, &mut spacing_ref, &mut spacing_n);
                    force_rehunt = true;
                    at_st.mode = at_cmd::OpMode::Hunt;
                }
                if force_rehunt {
                    force_rehunt = false;
                    locked = false;
                    consec_miss = TRACK_MISS_REACQ;
                    n_stable_hits = 0;
                    l1_campaign_active = false;
                    if !in_standby {
                        at_st.mode = at_cmd::OpMode::Hunt;
                    }
                }
                // Low-power: no ADC capture / L1 while in standby.
                // Still service AT here so AT+WAKE / AT+TUNE can exit without
                // waiting for a full track-loop turn that never runs capture.
                if in_standby {
                    let rehunt_sb = usb_idle_between(
                        &mut delay,
                        50,
                        &mut at_st,
                        &mut dpll,
                        &tb,
                        &mut pending_retune_hz,
                        &mut pending_standby,
                        &mut pending_l1_kick,
                        &mut pps_in,
                        &mut pps_diff,
                        &mut sync_in,
                        &mut buf_oe,
                        pps.oe_on(),
                    );
                    if rehunt_sb {
                        force_rehunt = true;
                    }
                    if pending_standby {
                        pending_standby = false;
                        enter_rf_standby(&mut tuner, &mut adc_pwrdwn, &mut at_st);
                        in_standby = true;
                    }
                    if let Some(hz) = pending_retune_hz.take() {
                        let from_sb = in_standby;
                        (track_buf, lif_amp) = retune_si2141(
                            &mut tuner,
                            &mut adc_pwrdwn,
                            &mut adc,
                            track_buf,
                            &mut delay,
                            &mut at_st,
                            hz,
                            from_sb,
                            "standby-exit",
                        );
                        ps_auto.on_rf(hz);
                        in_standby = false;
                        locked = false;
                        consec_miss = TRACK_MISS_REACQ;
                        n_l1_ok = 0;
                        l1_campaign_active = false;
                        l1_pending = false;
                        l1_cooldown = false;
                        last_cfo_hz = None;
                        cfo_bias_hz = 0.0;
                        cfo_bias_valid = false;
                        last_job_boot_cfo = f32::NAN;
                        last_l1_ok_us = None;
                        at_st.last_bsid = None;
                        at_st.n_l1_ok = 0;
                        at_st.n_boot_hits = 0;
                        n_hit = 0;
                        n_stable_hits = 0;
                        reset_track_after_retune(&mut dpll);
                        l1_job_floor = l1_job_seq.wrapping_add(1);
                        tb.clear_l1_gate();
                        reset_rate_obs(&mut cfo_ppb, &mut spacing_ref, &mut spacing_n);
                        force_rehunt = true;
                        at_st.mode = at_cmd::OpMode::Hunt;
                    }
                    if in_standby {
                        continue;
                    }
                }
            }

            // A job still in flight across a retune finishes on the old station; applying
            // it to the new one would arm the phase gate on the old epoch.
            let taken = match l1_ipc::try_take_result() {
                Some(r) if (r.0.wrapping_sub(l1_job_floor) as i32) < 0 => {
                    l1_pending = false;
                    #[cfg(feature = "usb-cdc")]
                    if at_cmd::log_level() >= 1 {
                        usb_io::log_fmt(format_args!(
                            "L1 drop job={} (submitted before retune, floor {})",
                            r.0, l1_job_floor
                        ));
                    }
                    None
                }
                other => other,
            };
            if let Some((jid, l1, t_p0_tb, peak_idx)) = taken {
                l1_pending = false;
                apply_l1_boot_sig(&mut dpll, &l1);
                log_l1_decode_stats(jid, &l1);
                // CFO prior: only CRC-grade paths. Pilot search on L1B-fail can be
                // wrong; bootstrap coarse is biased — do not blend fails into prior.
                if l1.l1b_ok && l1.l1d_ok {
                    // The station's own frame length settles T vs 2T (or a
                    // fraction) that hunt gaps and min_time_to_next cannot.
                    if let Some(k) = dpll.apply_signalled_frame(l1.frame.frame_ns) {
                        warn!(
                            "period: track rescaled by {=i64} to L1-Basic frame {=u64} ns",
                            k, l1.frame.frame_ns
                        );
                        #[cfg(feature = "usb-cdc")]
                        if at_cmd::log_level() >= 1 {
                            usb_io::log_fmt(format_args!(
                                "period: track {} to L1-Basic frame length {:.4} ms (k={})",
                                if k > 0 { "divided" } else { "multiplied" },
                                l1.frame.frame_ns as f64 / 1e6,
                                k.abs()
                            ));
                        }
                    }
                    // Signalled frame length vs the track's period and T_air.
                    #[cfg(feature = "usb-cdc")]
                    // Log when the length changes; `time_offset` moves every frame.
                    if l1.frame.frame_ns != 0
                        && l1.frame.frame_ns != last_frame.frame_ns
                        && at_cmd::log_level() >= 1
                    {
                        last_frame = l1.frame;
                        let f = l1.frame;
                        let (a, b) = if f.mode == 0 {
                            ("frame_length_5ms", "excess_samples")
                        } else {
                            ("time_offset", "additional_samples")
                        };
                        usb_io::log_fmt(format_args!(
                            "L1B frame: mode={} {a}={} {b}={} subframes={} symbols={} -> T_frame={:.4} ms (track {:.4} ms, T_air {:.4} ms)",
                            f.mode,
                            f.len_or_offset,
                            f.excess_or_additional,
                            f.subframes,
                            f.symbols,
                            f.frame_ns as f64 / 1e6,
                            dpll.t_frame_us as f64 / 1e3,
                            dpll.t_air_ns as f64 / 1e6
                        ));
                    }
                    last_cfo_hz = Some(track_cfo(&l1));
                    update_cfo_boot_bias(
                        &mut cfo_bias_hz,
                        &mut cfo_bias_valid,
                        last_job_boot_cfo,
                        l1.cfo_hz,
                    );
                    // fail_streak cleared only on *accepted* L1 (phase gate), not
                    // merely CRC — phase rejects must still accumulate.
                    let tai = timebase::Time96::from_tai_parts(l1.sec, l1.ms, l1.us, l1.ns);
                    tb.sync(timebase::cyccnt());
                    // Good CRC L1: phase step (on_l1 exits HoldoverL1). The
                    // L1 FLL stays off. Once rate-locked, bootstrap no longer
                    // owns ppb: gain drops to 1/5 and the phase integral does.
                    let allow_phase = true;
                    let allow_fll = false;
                    let rate_locked = l1_rate_locked(&dpll, n_l1_ok);
                    // Wide gate until 2nd L1 + T_air: open-loop crystal can
                    // accumulate tens of ms before bootstrap FLL runs.
                    // Steady-state: 100 ms (still < 1 frame ~246 ms).
                    let reject_ns = if n_l1_ok < 2 || !dpll.t_air_valid {
                        500_000_000i64 // 500 ms during acquisition
                    } else {
                        timebase::L1_PHASE_REJECT_NS
                    };
                    // CP edge is the frozen stamp. A finite symbol-0 lag moves
                    // it onto the first sample of the bootstrap and leaves
                    // peak_index / p0 with OFDM and signaling.
                    let p0_stamp = peak_idx.saturating_add(detect::CP_LEN_6250);
                    let stamp_index = peak_idx.saturating_sub(pending_l1_lead);
                    let mut t_stamp = t_p0_tb;
                    if let Some(dns) = l1dec::stamp_correction_ns(p0_stamp, stamp_index, l1.zc_lag)
                    {
                        t_stamp.add_ns(dns);
                    }
                    // Tap choice. Core 1 times the stamp on the first path above a quarter of
                    // the strongest; on a two-path channel the choice can flip between paths.
                    // Once locked, the timebase predicts the stamp to ~100 ns, so take the
                    // candidate closest to that prediction.
                    let tap_used = select_tap(
                        &tb,
                        n_l1_ok,
                        tai,
                        t_p0_tb,
                        p0_stamp,
                        stamp_index,
                        &l1,
                        dpll.cal_delay_ns,
                        &mut t_stamp,
                    );
                    #[cfg(not(feature = "usb-cdc"))]
                    let _ = tap_used;
                    #[cfg(feature = "usb-cdc")]
                    let n_taps = l1.zc_lag.is_finite() as u8
                        + l1.zc_alt.iter().filter(|v| v.is_finite()).count() as u8;
                    // Every CRC-good L1 feeds the CFO median, accepted or not:
                    // a rate that has gone wrong is exactly when fixes are
                    // being rejected. If the median crystal rate and `ppb`
                    // disagree by ppm, the loop state is wrong (the PI once
                    // ran to +457 ppm and could not get back): jump to it.
                    {
                        #[cfg(feature = "usb-cdc")]
                        let rf_hz = at_st.freq_hz;
                        #[cfg(not(feature = "usb-cdc"))]
                        let rf_hz = board::DEFAULT_CENTER_HZ;
                        let _ = cfo_ppb.push_cfo_hz(l1.cfo_hz, rf_hz);
                    }
                    // Before the rate has any estimate, seed it from the median CFO. A fresh lock at
                    // ppb = 0 drifts past the PI gate and the loop would never update.
                    if let Some(med) = cfo_ppb.median() {
                        let seeding = !tb.rate_learned();
                        let limit = if seeding {
                            timebase::CFO_NUDGE_DEAD_PPB
                        } else {
                            timebase::RATE_JUMP_PPB
                        };
                        if (med as i64 - tb.ppb as i64).abs() > limit as i64 {
                            let from = tb.ppb;
                            let d = tb.jump_rate_ppb(med);
                            if d != 0 {
                                let what = if seeding { "rate seed" } else { "rate jump" };
                                warn!(
                                    "{=str} {=i32} -> {=i32} ppb (CFO median)",
                                    what, from, tb.ppb
                                );
                                #[cfg(feature = "usb-cdc")]
                                if at_cmd::log_level() >= 1 {
                                    usb_io::log_fmt(format_args!(
                                        "{what} {from} -> {} ppb (CFO median {med}, |diff| > {limit} ppb)",
                                        tb.ppb
                                    ));
                                }
                            }
                        }
                    }
                    #[cfg(feature = "usb-cdc")]
                    {
                        let now_us = timer.get_counter().ticks();
                        service_pps_diff(&mut pps_in, &mut pps_diff, &mut tb, now_us, &mut buf_oe);
                    }
                    let (phase_err, interval_ns, mut freq_ppb, accepted) = tb.discipline_l1(
                        tai,
                        t_stamp,
                        dpll.cal_delay_ns,
                        allow_phase,
                        allow_fll,
                        reject_ns,
                        rate_locked,
                    );
                    if accepted {
                        l1_fail_streak = 0;
                        let _ = dpll.on_l1(tai, t_stamp);
                        if let Some(t_air) = dpll.learn_t_air(tai) {
                            info!(
                                "T_air learned {=i64} ns ({=f32} us) valid={}",
                                t_air,
                                t_air as f32 / 1000.0,
                                dpll.t_air_valid
                            );
                            #[cfg(feature = "usb-cdc")]
                            if at_cmd::log_level() >= 1 {
                                usb_io::log_fmt(format_args!(
                                    "T_air learned {:.3} us valid={}",
                                    t_air as f32 / 1000.0,
                                    dpll.t_air_valid as u8
                                ));
                            }
                        }
                        tb.freeze_ppb = false;
                        n_l1_ok = n_l1_ok.wrapping_add(1);
                        #[cfg(feature = "usb-cdc")]
                        let manual_ps = at_st.ps_hint.is_some();
                        #[cfg(not(feature = "usb-cdc"))]
                        let manual_ps = false;
                        ps_auto.on_ok(l1.ps, manual_ps);
                        last_raw_off_ns = phase_err;
                        last_l1_ok_us = Some(timer.get_counter().ticks());
                        l1_campaign_active = false;
                        l1_try = 0;
                        l1_cooldown = false;
                        lock_hold_start_us = None;
                        realign_dpll_next(
                            &mut dpll,
                            timer.get_counter().ticks(),
                            L1_REALIGN_MARGIN_US,
                        );
                        #[cfg(feature = "usb-cdc")]
                        {
                            at_st.n_l1_ok = n_l1_ok;
                            at_st.last_bsid = l1.bsid;
                            at_st.last_ps = l1.ps;
                            at_st.last_fec_mode = l1.fec_mode;
                            plp_log::on_l1_ok();
                            at_st.last_cfo_hz = l1.cfo_hz;
                            at_st.last_phase_ns = phase_err;
                            let (s, ns) = tai.to_sec_ns();
                            at_st.last_tai_sec = s;
                            at_st.last_tai_ns = ns;
                            at_st.mode = at_cmd::OpMode::Track;
                        }
                        // Shared TCXO: median CFO/f_RF nudges ppb only outside
                        // CFO_NUDGE_DEAD_PPB (200). The integral owns the rest.
                        // (The CFO sample was pushed before discipline_l1.)
                        if rate_locked {
                            if let Some(med) = cfo_ppb.median() {
                                freq_ppb = freq_ppb.saturating_add(tb.nudge_ppb(
                                    med,
                                    timebase::CFO_NUDGE_DEAD_PPB,
                                    timebase::CFO_NUDGE_STEP_PPB,
                                ));
                            }
                        }
                        if phase_err.abs() > 1_000_000_000 {
                            // Epoch snap: PIO delay was for old timeline — re-arm.
                            pps.invalidate();
                            info!(
                                "L1 OK n={=u32} job={=u32} TAI={=u32}.{=u16:03}{=u16:03}{=u16:03} cfo={=f32} snap ppb={=i32} peak={=usize} p0={=usize} lead={=usize} zlag={=f32}",
                                n_l1_ok, jid, l1.sec, l1.ms, l1.us, l1.ns, l1.cfo_hz, tb.ppb,
                                peak_idx, peak_idx.saturating_add(detect::CP_LEN_6250),
                                pending_l1_lead, l1.zc_lag
                            );
                            #[cfg(feature = "usb-cdc")]
                            if at_cmd::log_level() >= 1 {
                                let sub_ns =
                                    l1.ms as u32 * 1_000_000 + l1.us as u32 * 1_000 + l1.ns as u32;
                                let sec = l1.sec;
                                let cfo = l1.cfo_hz;
                                let p0 = peak_idx.saturating_add(detect::CP_LEN_6250);
                                usb_io::log_fmt(format_args!(
                                    "L1 OK n={n_l1_ok} TAI={sec}.{sub_ns:09} snap cfo={cfo} peak={peak_idx} p0={p0} lead={pending_l1_lead} zlag={:.2}",
                                    l1.zc_lag
                                ));
                            }
                        } else {
                            // phase_us = (TAI − T_local − cal) at boot stamp *before*
                            // phase step: instantaneous NCO/timebase error at that L1.
                            let p0 = peak_idx.saturating_add(detect::CP_LEN_6250);
                            info!(
                                "L1 OK n={=u32} job={=u32} TAI={=u32}.{=u16:03}{=u16:03}{=u16:03} cfo={=f32} phase_us={=f32} dT_s={=f32} f_ppb={=i32} nco_ppb={=i32} boot_ppm={=f32} peak={=usize} p0={=usize} lead={=usize} zlag={=f32}",
                                n_l1_ok,
                                jid,
                                l1.sec,
                                l1.ms,
                                l1.us,
                                l1.ns,
                                l1.cfo_hz,
                                phase_err as f32 / 1000.0,
                                interval_ns as f32 / 1.0e9,
                                freq_ppb,
                                tb.ppb,
                                dpll.boot_ppm(),
                                peak_idx,
                                p0,
                                pending_l1_lead,
                                l1.zc_lag
                            );
                            #[cfg(feature = "usb-cdc")]
                            if at_cmd::log_level() >= 1 {
                                usb_io::log_fmt(format_args!(
                                    "L1 OK n={n_l1_ok} phase_us={:.3} cfo={} bsid={:?} peak={peak_idx} p0={p0} dppb={freq_ppb} lead={pending_l1_lead} zlag={:.2} tap={tap_used}/{n_taps} f_mppb={} tau={:.0} sig_ns={:.0} gated={}",
                                    phase_err as f32 / 1000.0,
                                    l1.cfo_hz,
                                    l1.bsid,
                                    l1.zc_lag,
                                    tb.freq_mppb(),
                                    tb.pi_tau_s(),
                                    tb.pi_sigma_ns(),
                                    tb.pi_gated
                                ));
                            }
                        }
                    } else {
                        // CRC-good L1 but residual too large after first lock —
                        // do not step timebase / do not count L1ok.
                        l1_fail_streak = l1_fail_streak.wrapping_add(1);
                        ps_auto.on_fail(l1_fail_streak);
                        warn!(
                            "L1 reject job={=u32} |phase_us|={=f32} > {} us streak={=u32}",
                            jid,
                            phase_err as f32 / 1000.0,
                            (reject_ns / 1000) as u32,
                            l1_fail_streak
                        );
                        #[cfg(feature = "usb-cdc")]
                        if at_cmd::log_level() >= 1 {
                            usb_io::log_fmt(format_args!(
                                "L1 reject job={jid} phase_us={:.3} limit_us={} streak={} pi_gate_ns={:.0} gated={} tap={tap_used}/{n_taps}",
                                phase_err as f32 / 1000.0,
                                (reject_ns / 1000) as u32,
                                l1_fail_streak,
                                tb.pi_sigma_ns() * 6.0,
                                tb.pi_gated
                            ));
                        }
                    }
                } else if l1.l1b_ok {
                    // L1B CRC OK ⇒ OFDM+CFO good enough; keep refined prior for L1D retries.
                    if l1.cfo_hz.is_finite() && l1.cfo_hz.abs() > 1.0 {
                        last_cfo_hz = Some(l1.cfo_hz);
                        // A2: learn bias from L1B-OK pilot even when L1D fails.
                        update_cfo_boot_bias(
                            &mut cfo_bias_hz,
                            &mut cfo_bias_valid,
                            last_job_boot_cfo,
                            l1.cfo_hz,
                        );
                    }
                    l1_fail_streak = l1_fail_streak.wrapping_add(1);
                    ps_auto.on_fail(l1_fail_streak);
                    n_l1d_fail = n_l1d_fail.wrapping_add(1);
                    warn!(
                        "L1D fail job={=u32} cfo={=f32} gi={=f32} streak={=u32} l1d_ms={=u32} bp_d={=u16}/{=u8} synd_d={=u16} det_cells={=u32}",
                        jid,
                        l1.cfo_hz,
                        l1.gi_norm,
                        l1_fail_streak,
                        l1.l1d_ms,
                        l1.bp_iters_d,
                        l1.bp_passes_d,
                        l1.syndrome_d,
                        l1.detail_cells
                    );
                    #[cfg(feature = "usb-cdc")]
                    if at_cmd::log_level() >= 3 {
                        usb_io::log_fmt(format_args!(
                            "L1D fail job={jid} cfo={} gi={} streak={} synd_d={} det_cells={}",
                            l1.cfo_hz, l1.gi_norm, l1_fail_streak, l1.syndrome_d, l1.detail_cells,
                        ));
                    }
                } else {
                    l1_fail_streak = l1_fail_streak.wrapping_add(1);
                    ps_auto.on_fail(l1_fail_streak);
                    // Mode-resolve fail (no PS): gi=0, cfo=0, ofdm_ms=0 — not a GI fail.
                    // Real GI fail: mode was known (hint/sig) but capture_to_cells returned None
                    // (ofdm_ms > 0, still zero gi/cfo from fail_timed after OFDM attempt).
                    let mode_unknown = l1.ps_src == l1dec::PS_SRC_UNKNOWN;
                    let gi_like = l1.gi_norm == 0.0 && l1.cfo_hz == 0.0;
                    if mode_unknown {
                        // Boot-sig / hint path already logged via log_l1_decode_stats.
                        // Do not wipe CFO prior: CP track is fine; only mode is unknown.
                    } else if gi_like {
                        n_gi_fail = n_gi_fail.wrapping_add(1);
                        warn!(
                            "GI fail job={=u32} streak={=u32} ofdm_ms={=u32} prior={}",
                            jid,
                            l1_fail_streak,
                            l1.ofdm_ms,
                            last_cfo_hz.unwrap_or(f32::NAN)
                        );
                        #[cfg(feature = "usb-cdc")]
                        if at_cmd::log_level() >= 3 {
                            usb_io::log_fmt(format_args!(
                                "GI fail job={jid} streak={} ofdm_ms={} prior={}",
                                l1_fail_streak,
                                l1.ofdm_ms,
                                last_cfo_hz.unwrap_or(f32::NAN),
                            ));
                        }
                        // Only wipe prior on hard GI fail (no pilot estimate).
                        if n_l1_ok == 0 && l1_fail_streak >= 4 {
                            last_cfo_hz = None;
                        }
                    } else {
                        n_l1b_fail = n_l1b_fail.wrapping_add(1);
                        // Only keep pilot CFO when L1B is *close* (low syndrome).
                        // Keeping garbage CFOs (synd thousands) was poisoning the
                        // next search toward wrong aliases and inflating ofdm_ms.
                        let keep = l1.cfo_hz.is_finite()
                            && l1.cfo_hz.abs() > 100.0
                            && l1.gi_norm > 0.12
                            && l1.syndrome_b < 64
                            && l1.l1b_ms > 0
                            && l1.pilot_score >= 0.30;
                        if keep {
                            last_cfo_hz = Some(l1.cfo_hz);
                        }
                        warn!(
                            "L1B fail job={=u32} cfo={=f32} gi={=f32} streak={=u32} l1b_ms={=u32} bp_b={=u16}/{=u8} synd_b={=u16}",
                            jid,
                            l1.cfo_hz,
                            l1.gi_norm,
                            l1_fail_streak,
                            l1.l1b_ms,
                            l1.bp_iters_b,
                            l1.bp_passes_b,
                            l1.syndrome_b
                        );
                        #[cfg(feature = "usb-cdc")]
                        if at_cmd::log_level() >= 3 {
                            usb_io::log_fmt(format_args!(
                                "L1B fail job={jid} cfo={} gi={} streak={} synd_b={} keep_prior={}",
                                l1.cfo_hz, l1.gi_norm, l1_fail_streak, l1.syndrome_b, keep as u8,
                            ));
                        }
                    }
                }
                // Holdover only after acquisition — never block cold T_air learn.
                if l1_acquired(&dpll, n_l1_ok)
                    && l1_fail_streak >= L1_FAIL_STREAK_HOLDOVER
                    && matches!(dpll.lock, dpll::LockState::TimeLock)
                {
                    dpll.enter_holdover_l1();
                    warn!("HoldoverL1 (fail streak={=u32})", l1_fail_streak);
                }
                if l1_campaign_active && l1_try >= L1_MAX_TRIES {
                    l1_campaign_active = false;
                    l1_try = 0;
                    l1_cooldown = true;
                    lock_hold_start_us = None;
                    realign_dpll_now(&mut dpll, timer.get_counter().ticks());
                    let cd = L1_RETRY_BACKOFF_US;
                    warn!(
                        "L1 campaign exhausted — cooldown {=u32} ms",
                        (cd / 1000) as u32
                    );
                }
            }

            // L1 drought → HoldoverL1 only after T_air + ≥2 L1s (acq complete).
            if l1_acquired(&dpll, n_l1_ok) && matches!(dpll.lock, dpll::LockState::TimeLock) {
                if let Some(t0) = last_l1_ok_us {
                    let age = timer.get_counter().ticks().wrapping_sub(t0);
                    if age >= L1_HOLDOVER_US {
                        dpll.enter_holdover_l1();
                        warn!(
                            "HoldoverL1 (no L1 for {} s)",
                            (L1_HOLDOVER_US / 1_000_000) as u32
                        );
                    }
                }
            }

            // --- AT+PLPCAP: one raw window inside a frame for the host ---
            #[cfg(feature = "usb-cdc")]
            // Only on a fresh schedule: the dump stalls tracking for seconds, so
            // the next attempt waits for track hits to re-anchor it first.
            if locked
                && !l1_pending
                && l1_ipc::is_idle()
                && at_st.plp_cap.is_some()
                && consec_miss == 0
                && n_stable_hits >= L1_AFTER_HITS
            {
                let (off, want_words) = at_st.plp_cap.unwrap_or((0, 0));
                if let Some(cap) = l1_ipc::cap_l1_mut() {
                    if let Some(next_p0) = dpll.next_capture_start_us() {
                        let start = next_p0
                            .wrapping_add(dpll::CAPTURE_LEAD_US)
                            .wrapping_sub(L1_CAPTURE_LEAD_US);
                        let now = timer.get_counter().ticks();
                        if start > now.wrapping_add(100) {
                            wait_until_us(&timer, start, |now_us| {
                                #[cfg(feature = "usb-cdc")]
                                service_pps_diff(
                                    &mut pps_in,
                                    &mut pps_diff,
                                    &mut tb,
                                    now_us,
                                    &mut buf_oe,
                                );
                                #[cfg(not(feature = "usb-cdc"))]
                                let _ = now_us;
                            });
                        }
                    }
                    match plp_cap::capture(&mut adc, cap, off, want_words as usize) {
                        Ok((cap, info)) => {
                            at_st.plp_cap = None;
                            let cfo = last_cfo_hz.unwrap_or(f32::NAN);
                            let ok = plp_cap::dump(
                                &cap[..info.words],
                                &info,
                                off,
                                cfo,
                                at_st.freq_hz,
                                at_st.last_ps,
                                at_st.last_fec_mode,
                            );
                            if !ok {
                                usb_io::log_always("PLPCAP dump failed");
                            }
                            n_stable_hits = 0;
                            realign_dpll_now(&mut dpll, timer.get_counter().ticks());
                            continue;
                        }
                        Err((_cap, why)) => {
                            usb_io::log_always_fmt(format_args!("PLPCAP retry: {why}"));
                            // Fall through: the track capture below re-anchors
                            // the schedule (or counts the miss).
                            n_stable_hits = 0;
                            realign_dpll_now(&mut dpll, timer.get_counter().ticks());
                        }
                    }
                }
            }

            // --- Start / continue L1 campaign: one early capture → Core1 ---
            // One track hit since the last double-miss. The long capture below
            // still submits only when it actually sees a bootstrap.
            if locked
                && !l1_cooldown
                && n_stable_hits >= L1_AFTER_HITS
                && !l1_pending
                && l1_ipc::is_idle()
                && consec_miss == 0
            {
                if !l1_campaign_active {
                    l1_campaign_active = true;
                    l1_try = 0;
                }
                if l1_campaign_active && l1_try < L1_MAX_TRIES {
                    if let Some(l1cap) = l1_ipc::cap_l1_mut() {
                        // Schedule early long capture.
                        if let Some(next_p0) = dpll.next_capture_start_us() {
                            let start = next_p0
                                .wrapping_add(dpll::CAPTURE_LEAD_US)
                                .wrapping_sub(L1_CAPTURE_LEAD_US);
                            let now = timer.get_counter().ticks();
                            if start > now.wrapping_add(100) {
                                wait_until_us(&timer, start, |now_us| {
                                    #[cfg(feature = "usb-cdc")]
                                    service_pps_diff(
                                        &mut pps_in,
                                        &mut pps_diff,
                                        &mut tb,
                                        now_us,
                                        &mut buf_oe,
                                    );
                                    #[cfg(not(feature = "usb-cdc"))]
                                    let _ = now_us;
                                });
                            }
                        }
                        // Trim capture to L1_CAP_SINGLE_WORDS when L1-Basic confirms a single-symbol preamble.
                        #[cfg(feature = "usb-cdc")]
                        let ps_hint_cap = at_st.ps_hint.or(ps_auto.locked).unwrap_or(0xFF);
                        #[cfg(not(feature = "usb-cdc"))]
                        let ps_hint_cap = ps_auto.locked.unwrap_or(0xFF);
                        let cap_words = if n_l1_ok > 0 && l1dec::single_preamble_for(ps_hint_cap) {
                            L1_CAP_SINGLE_WORDS.min(l1cap.len())
                        } else {
                            l1cap.len()
                        };
                        let t_cap0 = timer.get_counter().ticks();
                        #[cfg(feature = "usb-cdc")]
                        let mut last_cap_pps_us = t_cap0;
                        let (l1cap, cyc_cap) = adc.capture_stamped_while(&mut l1cap[..cap_words], || {
                            #[cfg(feature = "usb-cdc")]
                            if pps_diff.hz > 1 {
                                let now_us = timer.get_counter().ticks();
                                if now_us.wrapping_sub(last_cap_pps_us) >= 1_000 {
                                    last_cap_pps_us = now_us;
                                    service_pps_diff(
                                        &mut pps_in,
                                        &mut pps_diff,
                                        &mut tb,
                                        now_us,
                                        &mut buf_oe,
                                    );
                                }
                            }
                        });
                        let t_cap_tb = tb.stamp_at_cyccnt(cyc_cap);
                        let s = detect::adc_stats_strided(l1cap, 8);
                        // Clipped IF destroys L1 soft bits — lower immediately
                        // (no cooldown) and skip this try. Raise is track-only.
                        if let Some((next, _)) = lif_amp_step(&s, lif_amp, false) {
                            if tuner.set_lif_amp(next).is_ok() {
                                lif_amp = next;
                                last_gain_adj_us = timer.get_counter().ticks();
                                #[cfg(feature = "usb-cdc")]
                                usb_io::log_fmt(format_args!(
                                    "L1 skip: ADC hot pp={} → amp={}",
                                    s.peak_to_peak(),
                                    lif_amp
                                ));
                            }
                            l1_try = l1_try.wrapping_add(1);
                            realign_dpll_now(&mut dpll, timer.get_counter().ticks());
                            continue;
                        }
                        // Two-band search first; widen to prefix, then full buffer on miss.
                        let det = {
                            let d = detect::detect_bootstrap_words_l1_fast(
                                l1cap,
                                L1_DETECT_PEAK_EST,
                                L1_DETECT_HALF_WIN,
                            );
                            if d.detected {
                                d
                            } else {
                                let d2 = detect::detect_bootstrap_words_locked(
                                    &l1cap[..L1_DETECT_PREFIX],
                                );
                                if d2.detected {
                                    d2
                                } else {
                                    detect::detect_bootstrap_words_locked(l1cap)
                                }
                            }
                        };
                        #[cfg(feature = "usb-cdc")]
                        if pps_diff.hz > 1 {
                            let now_us = timer.get_counter().ticks();
                            service_pps_diff(&mut pps_in, &mut pps_diff, &mut tb, now_us, &mut buf_oe);
                        }
                        l1_try = l1_try.wrapping_add(1);
                        #[cfg(feature = "usb-cdc")]
                        if det.detected {
                            log_bgap(&mut bgap_prev, cyc_cap, det.stamp_index, det.peak_index, 'L');
                        }
                        // Partner required (det.detected). Lone high CP peaks are not boots.
                        let l1_quality = det.detected && det.peak_metric >= L1_TRIGGER_MET;
                        // The long capture saw a bootstrap: tell the schedule
                        // where it was. Schedule only (TIMER us); the rate
                        // loop still takes track captures alone, because the
                        // two kinds of stamp have not been shown to agree.
                        if l1_quality {
                            dpll.touch_schedule(t_cap0.wrapping_add(
                                (det.p0_idx as u64 * 1_000_000u64) / (board::WORK_RATE_HZ as u64),
                            ));
                            last_p0 = det.p0_idx;
                            last_met = det.peak_metric;
                            #[cfg(feature = "usb-cdc")]
                            {
                                last_pom = det.peak_over_mean;
                            }
                            last_partner_d = det.partner_delta;
                            sec_hits = sec_hits.wrapping_add(1);
                        }
                        // Room for L1 is judged against the whole capture, not
                        // the detect prefix.
                        let early_for_l1 =
                            det.detected && detect::p0_early_enough(det.p0_idx, l1cap.len());
                        if s.energy_ok()
                            && early_for_l1
                            && det.peak_metric >= detect::EARLY_DUMP_THRESHOLD
                            && l1_quality
                        {
                            // L1D_time base = CP leading edge. peak_index stays the
                            // argmax for OFDM, signaling, and coarse CFO. When the
                            // symbol-0 Zadoff-Chu lag comes back with this job,
                            // the phase step adds stamp_correction_ns (part C,
                            // 520 bootstrap samples before the first arrival).
                            // stamp_sample: NCO+crystal-tick map (see timebase.rs).
                            // Do NOT feed L1 long-caps into the rate DPLL.
                            let t_boot = tb.stamp_sample(t_cap_tb, det.stamp_index);
                            // Cold only: seed prior from bootstrap CP phase (+ learned bias).
                            // After L1 lock, keep pilot-refined prior (boot is biased).
                            #[cfg(feature = "usb-cdc")]
                            let rf_hz = at_st.freq_hz;
                            #[cfg(not(feature = "usb-cdc"))]
                            let rf_hz = board::DEFAULT_CENTER_HZ;
                            let boot_cfo = l1dec::bootstrap_coarse_cfo(l1cap, det.peak_index);
                            last_job_boot_cfo = boot_cfo;
                            if n_l1_ok == 0 {
                                let bias = if cfo_bias_valid { cfo_bias_hz } else { 0.0 };
                                seed_cfo_from_bootstrap(&mut last_cfo_hz, boot_cfo, rf_hz, bias);
                            }
                            l1_job_seq = l1_job_seq.wrapping_add(1);
                            // Manual AT+PS= wins. Else the auto lock. Else signaling.
                            #[cfg(feature = "usb-cdc")]
                            let ps_hint = at_st.ps_hint.or(ps_auto.locked).unwrap_or(0xFF);
                            #[cfg(not(feature = "usb-cdc"))]
                            let ps_hint = ps_auto.locked.unwrap_or(0xFF);
                            let job = l1_ipc::L1Job {
                                id: l1_job_seq,
                                p0_idx: det.p0_idx,
                                peak_idx: det.peak_index,
                                prior_cfo_bits: l1_ipc::prior_cfo_bits(last_cfo_hz),
                                t_p0: t_boot,
                                // 0xFF ⇒ Core1 uses bootstrap ZC only (no silent default).
                                ps_hint,
                                rf_hz,
                            };
                            if l1_ipc::submit(job) {
                                l1_pending = true;
                                pending_l1_lead = det.peak_index.saturating_sub(det.stamp_index);
                                #[cfg(feature = "usb-cdc")]
                                {
                                    if ps_hint < 160 {
                                        usb_io::log_fmt(format_args!(
                                            "L1 submit job={} peak={} p0={} met={} d={} ps_hint={} rf={}",
                                            l1_job_seq,
                                            det.peak_index,
                                            det.p0_idx,
                                            det.peak_metric,
                                            det.partner_delta,
                                            ps_hint,
                                            rf_hz
                                        ));
                                    } else {
                                        usb_io::log_fmt(format_args!(
                                            "L1 submit job={} peak={} p0={} met={} d={} ps_hint=SIG rf={}",
                                            l1_job_seq,
                                            det.peak_index,
                                            det.p0_idx,
                                            det.peak_metric,
                                            det.partner_delta,
                                            rf_hz
                                        ));
                                    }
                                }
                                // Keep the very next bootstrap for a track capture.
                                // Skipping it left a 2-frame decode cycle with no
                                // track captures at all: the rate loop and the
                                // schedule both ran open.
                                realign_dpll_next(
                                    &mut dpll,
                                    timer.get_counter().ticks(),
                                    L1_REALIGN_MARGIN_US,
                                );
                                // Skip track capture this iteration (already used the slot).
                                continue;
                            }
                        } else {
                            realign_dpll_now(&mut dpll, timer.get_counter().ticks());
                            if l1_try >= L1_MAX_TRIES {
                                l1_campaign_active = false;
                                l1_try = 0;
                                l1_cooldown = true;
                                lock_hold_start_us = None;
                                let cd = L1_RETRY_BACKOFF_US;
                                warn!(
                                    "L1 early-gate exhausted try={=u32} met={=f32} early={} d={=i32} — cd {=u32} ms",
                                    L1_MAX_TRIES,
                                    det.peak_metric,
                                    det.early_for_l1,
                                    det.partner_delta,
                                    (cd / 1000) as u32
                                );
                            }
                        }
                    }
                }
            }

            // Back-off after an exhausted campaign → re-arm L1.
            if l1_cooldown && locked {
                let now = timer.get_counter().ticks();
                let need = L1_RETRY_BACKOFF_US;
                match lock_hold_start_us {
                    None => {
                        lock_hold_start_us = Some(now);
                    }
                    Some(t0) => {
                        let held = now.wrapping_sub(t0);
                        if held >= need {
                            l1_cooldown = false;
                        }
                    }
                }
            }

            // PPS + LED2: both PIO-driven; arm next second when idle.
            if n_l1_ok > 0 {
                let cyc = timebase::cyccnt();
                tb.sync(cyc);
                let _ = pps.try_schedule(&tb, cyc, &mut buf_oe);
            }
            // External 1PPS (J3) vs internal TAI second (AT+PPSDIFF=1).
            #[cfg(feature = "usb-cdc")]
            {
                let now_us = timer.get_counter().ticks();
                service_pps_diff(&mut pps_in, &mut pps_diff, &mut tb, now_us, &mut buf_oe);
            }
            {
                let now_us = timer.get_counter().ticks();
                if now_us.wrapping_sub(last_status_us) >= 1_000_000 {
                    last_status_us = now_us;
                    // Refresh RSSI for AT+CH? (post-tune read often −128 until AGC settles).
                    #[cfg(feature = "usb-cdc")]
                    if let Ok(st) = tuner.tuner_status() {
                        at_st.last_rssi = st.rssi;
                    }
                    let jitter = if sec_err_n > 0 {
                        sec_err_abs_sum / sec_err_n as f32
                    } else {
                        0.0
                    };
                    let (tai_s, tai_ns) = {
                        tb.sync(timebase::cyccnt());
                        tb.t.to_sec_ns()
                    };
                    let cfo_disp = last_cfo_hz.unwrap_or(f32::NAN);
                    let lock_tag = match dpll.lock {
                        dpll::LockState::Cold => 0u8,
                        dpll::LockState::RateLock => 1u8,
                        dpll::LockState::TimeLock => 2u8,
                        dpll::LockState::HoldoverL1 => 3u8,
                        dpll::LockState::HoldoverFull => 4u8,
                    };
                    // phase_us = (TAI − T_local − cal) at last L1 stamp, *before*
                    // the phase step. Not a live free-run residual. Epoch snap is
                    // huge (seconds of TAI); show NaN then so it is not mistaken
                    // for NCO error. Age = seconds since that observation.
                    let phase_disp = if last_raw_off_ns.abs() > 1_000_000_000 {
                        f32::NAN
                    } else {
                        last_raw_off_ns as f32 / 1000.0
                    };
                    let phase_age_s = last_l1_ok_us
                        .map(|t0| now_us.wrapping_sub(t0) / 1_000_000)
                        .unwrap_or(0);
                    info!(
                        "1s st={=u8} boot={=u32}/{=u32} miss={=u32} jitter_us={=f32} boot_ppm={=f32} nco_ppb={=i32} T_avg_us={=f32} T_air_us={=f32} air={} p0={=usize} met={=f32} d={=i32} cfo={=f32} l1_phase_us={=f32} phase_age_s={=u32} L1ok={=u32} fail_st={=u32} gi/b/d={=u32}/{=u32}/{=u32} PPS={=u32} pps_skip={=u32} TAI={=u32}.{=u32:09}",
                        lock_tag,
                        sec_hits,
                        sec_hits.wrapping_add(sec_miss),
                        sec_miss,
                        jitter,
                        dpll.boot_ppm(),
                        tb.ppb,
                        dpll.t_avg_ns as f32 / 1000.0,
                        dpll.t_air_ns as f32 / 1000.0,
                        dpll.t_air_valid,
                        last_p0,
                        last_met,
                        last_partner_d,
                        cfo_disp,
                        phase_disp,
                        phase_age_s as u32,
                        n_l1_ok,
                        l1_fail_streak,
                        n_gi_fail,
                        n_l1b_fail,
                        n_l1d_fail,
                        pps.n_armed(),
                        pps.n_skip,
                        tai_s,
                        tai_ns
                    );
                    #[cfg(feature = "usb-cdc")]
                    {
                        // 1 Hz status (respects AT+LOG=0 quiet).
                        at_st.n_boot_hits = at_st.n_boot_hits.wrapping_add(sec_hits);
                        at_st.last_cfo_hz = cfo_disp;
                        at_st.last_phase_ns = last_raw_off_ns;
                        if pps_diff.enabled {
                            usb_io::log_fmt(format_args!(
                                "1s st={lock_tag} boot={sec_hits}/{} miss={sec_miss} met={last_met} p/m={last_pom} d={last_partner_d} nco_ppb={} cfo={cfo_disp} L1ok={n_l1_ok} amp={lif_amp} PPS={} skip={} TAI={tai_s}.{tai_ns:09} ppsdiff n={} last_ns={} pin={} irq_ok={}",
                                sec_hits.wrapping_add(sec_miss),
                                tb.ppb,
                                pps.n_armed(),
                                pps.n_skip,
                                pps_diff.n,
                                pps_diff.last_diff_ns,
                                pps_diff.pin_hi,
                                pps_diff.irq_ok,
                            ));
                        } else {
                            usb_io::log_fmt(format_args!(
                                "1s st={lock_tag} boot={sec_hits}/{} miss={sec_miss} met={last_met} p/m={last_pom} d={last_partner_d} nco_ppb={} cfo={cfo_disp} L1ok={n_l1_ok} amp={lif_amp} PPS={} skip={} TAI={tai_s}.{tai_ns:09}",
                                sec_hits.wrapping_add(sec_miss),
                                tb.ppb,
                                pps.n_armed(),
                                pps.n_skip,
                            ));
                        }
                    }
                    let _ = last_boot_fll_step;
                    sec_hits = 0;
                    sec_miss = 0;
                    sec_err_abs_sum = 0.0;
                    sec_err_n = 0;
                }
            }

            if let Some(start) = dpll.next_capture_start_us() {
                let now = timer.get_counter().ticks();
                if start > now.wrapping_add(100) {
                    // Idle until next bootstrap; USB only early in the wait.
                    if l1_pending {
                        if wait_until_or_l1_result(&timer, start, |now_us| {
                            #[cfg(feature = "usb-cdc")]
                            service_pps_diff(
                                &mut pps_in,
                                &mut pps_diff,
                                &mut tb,
                                now_us,
                                &mut buf_oe,
                            );
                            #[cfg(not(feature = "usb-cdc"))]
                            let _ = now_us;
                        }) {
                            // Decode done: take it now and let the L1 campaign
                            // have this bootstrap.
                            continue;
                        }
                    } else {
                        wait_until_us(&timer, start, |now_us| {
                            #[cfg(feature = "usb-cdc")]
                            service_pps_diff(
                                &mut pps_in,
                                &mut pps_diff,
                                &mut tb,
                                now_us,
                                &mut buf_oe,
                            );
                            #[cfg(not(feature = "usb-cdc"))]
                            let _ = now_us;
                        });
                    }
                } else if now.wrapping_sub(start) > 100_000 && !l1_pending {
                    // >100 ms late (missed a whole frame slot) → re-acquire.
                    // Do **not** re-hunt while Core1 is mid-L1 (long ofdm would
                    // otherwise thrash into RELOCK every decode).
                    warn!(
                        "[bps-track] schedule slipped late_us={=u64} — re-hunt",
                        now.wrapping_sub(start)
                    );
                    locked = false;
                    lock_hold_start_us = None;
                    consec_miss = TRACK_MISS_REACQ;
                    n_stable_hits = 0;
                    l1_campaign_active = false;
                }
                // else: slightly late or on time — capture immediately
            }

            // Re-acquire only when not waiting on Core1 L1 (protect bootstrap).
            if (!locked || consec_miss >= TRACK_MISS_REACQ) && !l1_pending {
                // Bootstrap lost → freeze NCO rate (HoldoverFull).
                dpll.enter_holdover_full();
                tb.freeze_ppb = true;
                // Disarm schedule: free-run until a fresh inter-boot gap is
                // measured. Keeps t_frame_us as a soft prior only.
                dpll.n_period = 0;
                dpll.has_t_p0 = false;
                dpll.n_hits = 0;
                info!(
                    "[bps-track] re-acquiring… (HoldoverFull, free-run period, ppb frozen={=i32})",
                    tb.ppb
                );
                consec_miss = 0;
                n_stable_hits = 0;
                n_hit = 0;
                l1_campaign_active = false;
                l1_try = 0;
                #[cfg(feature = "usb-cdc")]
                {
                    at_st.mode = at_cmd::OpMode::Hunt;
                }
                #[cfg(feature = "usb-cdc")]
                let mut rehunt_log_us = timer.get_counter().ticks();
                // Heartbeat counters: captures, energy skips, best metric.
                #[cfg(feature = "usb-cdc")]
                let (mut rh_caps, mut rh_low, mut rh_best) = (0u32, 0u32, 0.0f32);
                loop {
                    // An L1 job in flight when a re-hunt begins leaves the IPC slot RESULT_READY
                    // once Core 1 finishes, so `cap_l1_mut()` stays `None`. Release it here.
                    let _ = l1_ipc::try_take_result();
                    #[cfg(feature = "usb-cdc")]
                    {
                        let now = timer.get_counter().ticks();
                        if now.wrapping_sub(rehunt_log_us) >= 10_000_000 {
                            rehunt_log_us = now;
                            usb_io::log_fmt(format_args!(
                                "re-hunt: hits={} rej={} ready={} caps={} low_energy={} best_met={:.3} cap={} PPS={}",
                                dpll.n_hits,
                                dpll.n_rejected,
                                dpll.schedule_ready() as u8,
                                rh_caps,
                                rh_low,
                                rh_best,
                                if l1_ipc::is_idle() {
                                    "L1"
                                } else {
                                    "track (L1 busy)"
                                },
                                pps.n_armed()
                            ));
                            (rh_caps, rh_low, rh_best) = (0, 0, 0.0);
                        }
                    }
                    // Keep PPS+LED alive during re-hunt (timebase free-runs on NCO).
                    if n_l1_ok > 0 {
                        let cyc = timebase::cyccnt();
                        tb.sync(cyc);
                        let _ = pps.try_schedule(&tb, cyc, &mut buf_oe);
                    }
                    #[cfg(feature = "usb-cdc")]
                    {
                        let now_us = timer.get_counter().ticks();
                        service_pps_diff(&mut pps_in, &mut pps_diff, &mut tb, now_us, &mut buf_oe);
                    }

                    // --- capture + detect only ---
                    // Same as initial hunt: scheduled long CAP while learning T.
                    let learning = dpll.n_hits > 0 && !dpll.schedule_ready();
                    if learning {
                        let now = timer.get_counter().ticks();
                        if let Some(start) = dpll.learning_capture_start_after(now) {
                            if start > now.wrapping_add(100) {
                                wait_until_us(&timer, start, |now_us| {
                                    #[cfg(feature = "usb-cdc")]
                                    service_pps_diff(
                                        &mut pps_in,
                                        &mut pps_diff,
                                        &mut tb,
                                        now_us,
                                        &mut buf_oe,
                                    );
                                    #[cfg(not(feature = "usb-cdc"))]
                                    let _ = now_us;
                                });
                            }
                        }
                    }
                    let t_cap0 = timer.get_counter().ticks();
                    let det = if let Some(l1cap) = l1_ipc::cap_l1_mut() {
                        let l1cap = adc.capture(l1cap);
                        let s = detect::adc_stats(l1cap);
                        #[cfg(feature = "usb-cdc")]
                        {
                            rh_caps = rh_caps.wrapping_add(1);
                            if !s.energy_ok() {
                                rh_low = rh_low.wrapping_add(1);
                            }
                        }
                        if !s.energy_ok() {
                            #[cfg(feature = "usb-cdc")]
                            {
                                let _ = usb_idle_between(
                                    &mut delay,
                                    if learning { 1 } else { 80 },
                                    &mut at_st,
                                    &mut dpll,
                                    &tb,
                                    &mut pending_retune_hz,
                                    &mut pending_standby,
                                    &mut pending_l1_kick,
                                    &mut pps_in,
                                    &mut pps_diff,
                                    &mut sync_in,
                                    &mut buf_oe,
                                    pps.oe_on(),
                                );
                                if pending_standby {
                                    pending_standby = false;
                                    enter_rf_standby(&mut tuner, &mut adc_pwrdwn, &mut at_st);
                                    in_standby = true;
                                }
                                if let Some(hz) = pending_retune_hz.take() {
                                    let from_sb = in_standby;
                                    (track_buf, lif_amp) = retune_si2141(
                                        &mut tuner,
                                        &mut adc_pwrdwn,
                                        &mut adc,
                                        track_buf,
                                        &mut delay,
                                        &mut at_st,
                                        hz,
                                        from_sb,
                                        "hunt",
                                    );
                                    ps_auto.on_rf(hz);
                                    in_standby = false;
                                    reset_track_after_retune(&mut dpll);
                                    l1_job_floor = l1_job_seq.wrapping_add(1);
                                    tb.clear_l1_gate();
                                    reset_rate_obs(&mut cfo_ppb, &mut spacing_ref, &mut spacing_n);
                                    n_hit = 0;
                                    n_stable_hits = 0;
                                }
                            }
                            #[cfg(not(feature = "usb-cdc"))]
                            delay.delay_ms(80);
                            continue;
                        }
                        let det = detect::detect_bootstrap_words(l1cap);
                        #[cfg(feature = "usb-cdc")]
                        if det.peak_metric > rh_best {
                            rh_best = det.peak_metric;
                        }
                        if det.detected && det.peak_metric >= TRACK_LOCK_MET {
                            try_apply_boot_sig(&mut dpll, l1cap, det.p0_idx);
                        }
                        det
                    } else {
                        track_buf = adc.capture(track_buf);
                        let s = detect::adc_stats(track_buf);
                        if !s.energy_ok() {
                            #[cfg(feature = "usb-cdc")]
                            {
                                let _ = usb_idle_between(
                                    &mut delay,
                                    80,
                                    &mut at_st,
                                    &mut dpll,
                                    &tb,
                                    &mut pending_retune_hz,
                                    &mut pending_standby,
                                    &mut pending_l1_kick,
                                    &mut pps_in,
                                    &mut pps_diff,
                                    &mut sync_in,
                                    &mut buf_oe,
                                    pps.oe_on(),
                                );
                            }
                            #[cfg(not(feature = "usb-cdc"))]
                            delay.delay_ms(80);
                            continue;
                        }
                        detect::detect_bootstrap_words(track_buf)
                    };
                    if det.detected && det.peak_metric >= TRACK_LOCK_MET {
                        let t_p0 = t_cap0.wrapping_add(
                            (det.p0_idx as u64 * 1_000_000u64) / (board::WORK_RATE_HZ as u64),
                        );
                        #[cfg(feature = "usb-cdc")]
                        let gap_us = if dpll.n_hits > 0 {
                            t_p0.wrapping_sub(dpll.last_hit_us) as i64
                        } else {
                            -1
                        };
                        let period_us = dpll.on_hit(t_p0);
                        n_hit = n_hit.wrapping_add(1);
                        n_stable_hits = n_stable_hits.wrapping_add(1).max(1);
                        lock_hold_start_us = Some(t_p0);
                        last_p0 = det.p0_idx;
                        last_met = det.peak_metric;
                        #[cfg(feature = "usb-cdc")]
                        {
                            last_pom = det.peak_over_mean;
                        }
                        last_partner_d = det.partner_delta;
                        // Free-run until a measured inter-boot gap arms the schedule.
                        // Leaving on the first hit used NOMINAL_FRAME_US and caused
                        // eternal RELOCK thrash when the station period ≠ 246 ms.
                        if dpll.schedule_ready() {
                            locked = true;
                            (lock_slots, lock_hits) = (0, 0);
                            tb.freeze_ppb = false;
                            if dpll.lock == dpll::LockState::HoldoverFull {
                                dpll.lock = if n_l1_ok > 0 {
                                    dpll::LockState::HoldoverL1
                                } else {
                                    dpll::LockState::RateLock
                                };
                            }
                            info!(
                                "  RELOCK p0={=usize} met={=f32} p/m={=f32} partner_d={=i32} T_frame_us={=f32} hits={=u32}",
                                det.p0_idx,
                                det.peak_metric,
                                det.peak_over_mean,
                                det.partner_delta,
                                dpll.t_frame_us,
                                n_hit
                            );
                            #[cfg(feature = "usb-cdc")]
                            {
                                at_st.mode = at_cmd::OpMode::Track;
                                usb_io::log_fmt(format_args!(
                                    "RELOCK p0={} met={} p/m={} T_frame_ms={:.3} hits={}",
                                    det.p0_idx,
                                    det.peak_metric,
                                    det.peak_over_mean,
                                    dpll.t_frame_us / 1000.0,
                                    n_hit
                                ));
                            }
                            break;
                        }
                        info!(
                            "  RELOCK hit p0={=usize} met={=f32} period_us={=f32} rej={=u32} (free-run)",
                            det.p0_idx,
                            det.peak_metric,
                            period_us.unwrap_or(f32::NAN),
                            dpll.n_rejected
                        );
                        #[cfg(feature = "usb-cdc")]
                        usb_io::log_fmt(format_args!(
                            "RELOCK hit p0={} met={} p/m={} gap_ms={:.1} free-run (hits={} rej={} Tms={:.1} tmin={}..{} ready={})",
                            det.p0_idx,
                            det.peak_metric,
                            det.peak_over_mean,
                            gap_us as f32 / 1000.0,
                            n_hit,
                            dpll.n_rejected,
                            dpll.t_frame_us / 1000.0,
                            dpll.min_time_us / 1000,
                            dpll.min_time_hi_us / 1000,
                            dpll.schedule_ready() as u8
                        ));
                        // Dense free-run while learning T — no long idle.
                        continue;
                    }
                    // Miss: short idle between free-run captures. Stay denser while
                    // period-learning (already have ≥1 hit) so the next boot is not
                    // lost in an 80 ms gap.
                    let miss_idle_ms: u32 = if dpll.n_hits > 0 && !dpll.schedule_ready() {
                        1
                    } else {
                        80
                    };
                    #[cfg(feature = "usb-cdc")]
                    {
                        let want_rehunt = usb_idle_between(
                            &mut delay,
                            miss_idle_ms,
                            &mut at_st,
                            &mut dpll,
                            &tb,
                            &mut pending_retune_hz,
                            &mut pending_standby,
                            &mut pending_l1_kick,
                            &mut pps_in,
                            &mut pps_diff,
                            &mut sync_in,
                            &mut buf_oe,
                            pps.oe_on(),
                        );
                        if pending_standby {
                            pending_standby = false;
                            enter_rf_standby(&mut tuner, &mut adc_pwrdwn, &mut at_st);
                            in_standby = true;
                        }
                        if let Some(hz) = pending_retune_hz.take() {
                            let from_sb = in_standby;
                            (track_buf, lif_amp) = retune_si2141(
                                &mut tuner,
                                &mut adc_pwrdwn,
                                &mut adc,
                                track_buf,
                                &mut delay,
                                &mut at_st,
                                hz,
                                from_sb,
                                "hunt",
                            );
                            ps_auto.on_rf(hz);
                            in_standby = false;
                            reset_track_after_retune(&mut dpll);
                            l1_job_floor = l1_job_seq.wrapping_add(1);
                            tb.clear_l1_gate();
                            reset_rate_obs(&mut cfo_ppb, &mut spacing_ref, &mut spacing_n);
                            n_hit = 0;
                            n_stable_hits = 0;
                        }
                        // AT+RST while free-running: restart period learn cleanly.
                        if want_rehunt {
                            reset_track_after_retune(&mut dpll);
                            l1_job_floor = l1_job_seq.wrapping_add(1);
                            n_hit = 0;
                            n_stable_hits = 0;
                        }
                    }
                    #[cfg(not(feature = "usb-cdc"))]
                    delay.delay_ms(miss_idle_ms);
                }
                continue;
            }

            // Skip short track capture if we just did a long L1 capture this iter
            // (still poll schedule). Prefer always track so DPLL never starves.
            // Stamp *start* of capture; RF p0 time = start + p0_idx / Fs.
            let trk_planned_us = dpll.next_capture_start_us();
            let t_cap0 = timer.get_counter().ticks();
            let (tb_buf, cyc_cap) = adc.capture_stamped(track_buf);
            track_buf = tb_buf;
            let t_cap_tb = tb.stamp_at_cyccnt(cyc_cap);
            let s = detect::adc_stats(track_buf);
            // Symmetric LIF adapt: lower on clip, raise when quiet. ±STEP with
            // ~2 s cooldown so AGC/IF settle and we don't thrash amp.
            {
                let now_g = timer.get_counter().ticks();
                if now_g.wrapping_sub(last_gain_adj_us) > LIF_GAIN_COOLDOWN_US {
                    if let Some((next, tag)) = lif_amp_step(&s, lif_amp, true) {
                        #[cfg(not(feature = "usb-cdc"))]
                        let _ = tag;
                        if tuner.set_lif_amp(next).is_ok() {
                            lif_amp = next;
                            last_gain_adj_us = now_g;
                            #[cfg(feature = "usb-cdc")]
                            usb_io::log_fmt(format_args!(
                                "gain: ADC {} pp={} → amp={}",
                                tag,
                                s.peak_to_peak(),
                                lif_amp
                            ));
                        }
                    }
                }
            }
            let det = detect::detect_bootstrap_words_locked(track_buf);
            let energy_ok = s.energy_ok();
            // Partner spacing required always. A lone high |P|/E peak (d=0) is common
            // on strong ATSC 1.0 / multipath / broadband IF and is not a bootstrap.
            let hit = energy_ok && det.detected && det.peak_metric >= TRACK_HIT_MET;

            frame_i = frame_i.wrapping_add(1);
            #[cfg(feature = "usb-cdc")]
            if hit {
                log_bgap(&mut bgap_prev, cyc_cap, det.stamp_index, det.peak_index, 'T');
            }
            #[cfg(not(feature = "usb-cdc"))]
            let _ = cyc_cap;
            if hit {
                consec_miss = 0;
                lock_slots = lock_slots.saturating_add(1);
                lock_hits = lock_hits.saturating_add(1);
                n_hit = n_hit.wrapping_add(1);
                n_stable_hits = n_stable_hits.wrapping_add(1);
                sec_hits = sec_hits.wrapping_add(1);
                last_p0 = det.p0_idx;
                last_met = det.peak_metric;
                #[cfg(feature = "usb-cdc")]
                {
                    last_pom = det.peak_over_mean;
                }
                last_partner_d = det.partner_delta;
                // Hopped partner spacing is the other CP. The reference walks
                // ±1 sample per hit and settles on the median. After a few
                // hits, a gap more than 16 samples off it skips the FLL.
                let d_sp = det.partner_delta;
                let spacing_hop = spacing_n >= SPACING_HOP_MIN_HITS
                    && (d_sp - spacing_ref).abs() > SPACING_HOP_SAMPLES;
                if spacing_n == 0 {
                    spacing_ref = d_sp;
                } else if d_sp > spacing_ref {
                    spacing_ref += 1;
                } else if d_sp < spacing_ref {
                    spacing_ref -= 1;
                }
                spacing_n = spacing_n.saturating_add(1);
                let t_p0 = t_cap0.wrapping_add(
                    (det.p0_idx as u64 * 1_000_000u64) / (board::WORK_RATE_HZ as u64),
                );
                // Rate from Time96 (CYCCNT) only — same clock as the NCO.
                // Schedule uses TIMER µs via touch_schedule (p0 stays the argmax).
                // The FLL gap uses the CP leading edge.
                let t_boot = tb.stamp_sample(t_cap_tb, det.stamp_index);
                let gap = dpll.on_hit_time(t_boot);
                // Phase step makes this gap long. Drop it from the FLL error
                // only; a rejected gap still consumes the credit.
                let step_credit = tb.take_fll_step_credit();
                dpll.touch_schedule(t_p0);
                // Bootstrap CP CFO: cold-start seed only (+ learned pilot−boot bias).
                if n_l1_ok == 0 && det.detected && det.peak_metric >= TRACK_HIT_MET {
                    let boot_cfo = l1dec::bootstrap_coarse_cfo(track_buf, det.peak_index);
                    #[cfg(feature = "usb-cdc")]
                    let rf = at_st.freq_hz;
                    #[cfg(not(feature = "usb-cdc"))]
                    let rf = board::DEFAULT_CENTER_HZ;
                    let bias = if cfo_bias_valid { cfo_bias_hz } else { 0.0 };
                    seed_cfo_from_bootstrap(&mut last_cfo_hz, boot_cfo, rf, bias);
                }
                let mut err_us = 0.0f32;
                if let Some(g) = gap {
                    err_us = g.period_ns as f32 / 1000.0 - dpll.t_frame_us;
                    sec_err_abs_sum +=
                        (g.gap_ns as f32 / 1000.0 - g.k as f32 * dpll.t_frame_us).abs();
                    sec_err_n = sec_err_n.wrapping_add(1);
                    // Acquire only. TimeLock (once the integral is on) and
                    // HoldoverL1 both leave ppb alone. A hopped partner spacing
                    // does too. The phase-step credit is consumed above either
                    // way, so a later gap does not subtract a jump already taken.
                    if dpll.bootstrap_fll_enabled()
                        && !spacing_hop
                        && !l1_rate_locked(&dpll, n_l1_ok)
                    {
                        let fll_err = g.fll_err_ns.saturating_sub(step_credit);
                        last_boot_fll_step = tb.bootstrap_fll(fll_err, dpll.t_air_ns);
                    }
                }
                // Verbose only pre-first-L1 (then 1s summary).
                if n_l1_ok == 0 && (frame_i % 5 == 0) {
                    info!(
                        "track n={=u32} met={=f32} p0={=usize} d={=i32} err_us={=f32} boot_ppm={=f32} nco={=i32} air={} hits={=u32}",
                        frame_i,
                        det.peak_metric,
                        det.p0_idx,
                        det.partner_delta,
                        err_us,
                        dpll.boot_ppm(),
                        tb.ppb,
                        dpll.t_air_valid,
                        n_hit
                    );
                }
            } else {
                // `AT+LOG=3`: why this slot missed. `late_us` is how far the
                // capture started after its planned time (negative = early).
                #[cfg(feature = "usb-cdc")]
                if at_cmd::log_level() >= 3 {
                    let late = trk_planned_us
                        .map(|p| t_cap0.wrapping_sub(p) as i64)
                        .unwrap_or(i64::MIN);
                    usb_io::log_fmt(format_args!(
                        "trk miss met={} peak={} d={} det={} e_ok={} late_us={} l1_pend={} pp={} alt={} alt_met={}",
                        det.peak_metric,
                        det.peak_index,
                        det.partner_delta,
                        det.detected as u8,
                        energy_ok as u8,
                        late,
                        l1_pending as u8,
                        s.peak_to_peak(),
                        det.alt_index,
                        det.alt_metric,
                    ));
                }
                #[cfg(not(feature = "usb-cdc"))]
                let _ = trk_planned_us;
                consec_miss = consec_miss.wrapping_add(1);
                n_miss = n_miss.wrapping_add(1);
                sec_miss = sec_miss.wrapping_add(1);
                lock_slots = lock_slots.saturating_add(1);
                // Wrong-period guard. A correct lock catches nearly every
                // slot; a harmonic alias forced by the signalled window
                // catches one in two or three, never misses enough in a row to
                // re-hunt, and never starts L1. Drop the window and re-hunt.
                if lock_slots >= WRONG_PERIOD_SLOTS
                    && lock_hits.saturating_mul(2) < lock_slots
                    && dpll.has_min_time()
                {
                    dpll.min_time_distrusted = true;
                    warn!(
                        "period: {=u32}/{=u32} slots hit at T={=f32} ms; ignoring min_time_to_next, re-hunting",
                        lock_hits,
                        lock_slots,
                        dpll.t_frame_us / 1000.0
                    );
                    #[cfg(feature = "usb-cdc")]
                    if at_cmd::log_level() >= 1 {
                        usb_io::log_fmt(format_args!(
                            "period: {lock_hits}/{lock_slots} slots hit at T={:.3} ms; signalled min_time_to_next {}..{} ms ignored, re-hunting",
                            dpll.t_frame_us / 1000.0,
                            dpll.min_time_us / 1000,
                            dpll.min_time_hi_us / 1000
                        ));
                    }
                    consec_miss = TRACK_MISS_REACQ;
                    (lock_slots, lock_hits) = (0, 0);
                }
                // Two misses in a row: the last bootstrap is stale. One new hit re-arms L1.
                if consec_miss >= 2 {
                    n_stable_hits = 0;
                }
                // Keep DPLL phase only when the schedule is armed with a real
                // measured period. Advancing by cold-seed 246 ms during free-run
                // walks the prediction off the true cadence forever.
                if dpll.schedule_ready() {
                    dpll.last_hit_us = dpll.last_hit_us.wrapping_add(dpll.t_frame_us as u64);
                }
            }
        }
    }

    // =====================================================================
    // Stage 4 — free-run bootstrap detect (no schedule; bring-up default)
    // =====================================================================
    #[cfg(not(feature = "bps-track"))]
    {
        info!(
            "[stage 4] bootstrap CP-corr (d={} L={} spacing={}±{} @ {} Msps, |P|/E th={})",
            detect::BOOTSTRAP_DELAY,
            detect::CORR_WINDOW,
            detect::SYM01_SPACING,
            detect::SPACING_TOL,
            board::WORK_RATE_HZ / 1_000_000,
            detect::DETECT_THRESHOLD
        );
        info!(
            "  gates: partner spacing + pp>={} (energy); antenna-off should not detect",
            detect::MIN_PP_FOR_DETECT
        );
        let mut window: u32 = 0;
        let mut n_det: u32 = 0;
        loop {
            cap_buf = adc.capture(cap_buf);
            let s = detect::adc_stats(cap_buf);
            let rssi = tuner.tuner_status().map(|t| t.rssi).unwrap_or(-128);
            let x = detect::mix_decimate(cap_buf, cplx);
            let mut det = detect::detect_bootstrap(x);
            let energy_ok = s.energy_ok();
            if det.detected && !energy_ok {
                det.detected = false;
            }
            window = window.wrapping_add(1);
            if det.detected {
                n_det = n_det.wrapping_add(1);
            }
            info!(
                "  win {=u32}: peak={=f32} mean={=f32} p/m={=f32} idx={=usize} partner_d={=i32} pp={=u8} rssi={=i8} energy={} det={} ({}/{})",
                window,
                det.peak_metric,
                det.mean_metric,
                det.peak_over_mean,
                det.peak_index,
                det.partner_delta,
                s.peak_to_peak(),
                rssi,
                energy_ok,
                det.detected,
                n_det,
                window
            );
            if det.detected {
                info!(
                    "  *** BOOTSTRAP (metric {=f32} partner_d={=i32}) ***",
                    det.peak_metric, det.partner_delta
                );
                blink(&mut delay, &mut led1, 6);
                blink(&mut delay, &mut led2, 6);
            } else {
                led2.set_low().ok();
                delay.delay_ms(50);
                led2.set_high().ok();
            }
            delay.delay_ms(200);
        }
    }

}

/// Probe every 7-bit I²C address with a 1-byte read; log and return the ACKs.
fn i2c_scan<I: I2c>(i2c: &mut I) -> heapless::Vec<u8, 16> {
    info!("  I2C scan (0x08..=0x77):");
    let mut found: heapless::Vec<u8, 16> = heapless::Vec::new();
    for addr in 0x08u8..=0x77 {
        let mut b = [0u8; 1];
        if i2c.read(addr, &mut b).is_ok() {
            let who = match addr {
                board::I2C_ADDR_DAC => " <- AGC DAC (DAC081C081)",
                board::I2C_ADDR_DAC_BROADCAST => " <- DAC broadcast addr (still the DAC)",
                board::I2C_ADDR_SI2141 => " <- Si2141 tuner",
                _ => "",
            };
            info!(
                "    ACK @ 0x{=u8:02x} (byte0=0x{=u8:02x}){=str}",
                addr, b[0], who
            );
            found.push(addr).ok();
        }
    }
    if found.is_empty() {
        warn!("    NOTHING ACKed — check: (1) board USB 5V power (tuner rail is USB->LDO,");
        warn!("    separate from the Pico's own supply); (2) SDA/SCL on GPIO0/1; (3) tuner");
        warn!("    reference clock (Y3 24 MHz TCXO → U9 → Si2141 EXTCLK) and ADDR open (0x60).");
    } else {
        info!("    {=usize} device(s) found", found.len());
    }
    found
}

/// Blink a LED `n` times (~10 Hz).
#[allow(dead_code)] // used by non-`bps-track` stages / iq-dump paths
fn blink(delay: &mut Delay, led: &mut impl OutputPin, n: u8) {
    for _ in 0..n {
        led.set_high().ok();
        delay.delay_ms(50);
        led.set_low().ok();
        delay.delay_ms(50);
    }
}


/// Log a fatal error and park, alternating the LEDs forever.
fn fatal(
    delay: &mut Delay,
    led1: &mut impl OutputPin,
    led2: &mut impl OutputPin,
    msg: &str,
    e: si2141::Error,
) -> ! {
    error!("FATAL: {} ({})", msg, e);
    loop {
        led1.set_high().ok();
        led2.set_low().ok();
        delay.delay_ms(150);
        led1.set_low().ok();
        led2.set_high().ok();
        delay.delay_ms(150);
    }
}

/// `picotool info` metadata.
#[link_section = ".bi_entries"]
#[used]
pub static PICOTOOL_ENTRIES: [hal::binary_info::EntryAddr; 3] = [
    hal::binary_info::rp_cargo_bin_name!(),
    hal::binary_info::rp_cargo_version!(),
    hal::binary_info::rp_program_description!(
        c"BPSTuner bring-up: Si2141 + AD9283 + bootstrap detect"
    ),
];
