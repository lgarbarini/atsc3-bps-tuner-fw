//! 96-bit TAI timebase: whole seconds + 2⁻³² fractional second + NCO fine phase.
//!
//! Layout:
//! ```text
//!   tai_sec[31:0] | frac_sec[31:0] | nco_phase[31:0]
//! ```
//! Dual-loop disciplining:
//! - **Frequency**: bootstrap FLL vs learned `T_air` during acquisition only.
//!   TimeLock and L1 holdover both leave `ppb` frozen at the last integral
//!   update; a gap discriminator still saw hundreds of nanoseconds and walked
//!   the rate. Once L1 rate-lock holds (T_air valid, ≥2 accepted L1s,
//!   TimeLock), rate is a slow integral of the L1 phase residual. A median of
//!   CFO/f_RF nudges `ppb` only when it disagrees by more than 200 ppb.
//! - **Phase (sparse L1)**: half residual while acquiring. Once rate-lock
//!   holds and |err| < 5 ms, step by 1/5. Full step on first lock or
//!   |err| ≥ 5 ms.
//!
//! # Timestamping (systematics we care about)
//!
//! - **L1D_time** (A/322): emission time of the **first sample of the first
//!   bootstrap** of the frame. The capture freezes the CP leading edge
//!   (`stamp_index`). When symbol 0's Zadoff-Chu lag is finite, Core 0 adds
//!   `stamp_correction_ns` before the phase step so the stamp is the start of
//!   part C (520 bootstrap samples before the first arrival of part A).
//!   The integer argmax stays `peak_index` for OFDM, signaling, and CFO.
//!   A-part `p0` is not the L1D_time reference.
//! - **Sample map**: work-rate indices are converted to **sysclk ticks** (same
//!   crystal as CYCCNT/PIO ADC) and advanced with the **current NCO addend**, so
//!   we do not mix nominal-Fs SI seconds with NCO-corrected time.
//! - **`diff_ns`**: uses full 96-bit phase (sec|frac|nco), not frac alone.
//! - **`CAL_DELAY_NS`**: RF/IF/cable delay (TAI emission → ADC). Default 0; tune
//!   on air if mean residual is a fixed offset after rate lock.

use crate::board;

/// Nominal sysclk (must match `board::SYS_CLOCK_HZ`).
pub const SYS_HZ: u64 = board::SYS_CLOCK_HZ as u64;

/// 2⁶⁴ / SYS_HZ — phase advance per sysclk tick (integer DDS).
pub const ADDEND_NOM: u64 = ((1u128 << 64) / SYS_HZ as u128) as u64;

/// TAI−UTC leap seconds (v1 fixed).
pub const TAI_UTC_OFFSET_S: i32 = 37;

/// Default RF/IF/cable delay: emission → ADC (ns). Runtime value lives on
/// `FrameDpll::cal_delay_ns` (set via `AT+DELAY=` when `usb-cdc` is built).
pub const CAL_DELAY_NS: i64 = 0;

/// Sysclk ticks from CYCCNT latch to first work-rate sample in the DMA buffer.
/// PIO/DMA arm is not zero; leave 0 until measured (constant bias only).
pub const CAPTURE_TO_FIRST_SAMPLE_TICKS: u64 = 0;

/// Bootstrap FLL proportional gain (×1/1000 of instantaneous ppb estimate).
/// Softened from 0.10 → 0.025 so peak jitter does not walk phase by ~±100 µs
/// between sparse L1 steps while still pulling crystal offset at acquire.
const BOOT_FLL_GAIN_NUM: i64 = 25;
const BOOT_FLL_GAIN_DEN: i64 = 1000;
/// Max |Δppb| applied per bootstrap hit while acquiring.
const BOOT_FLL_STEP_MAX: i32 = 1_000;

/// L1 FLL assist (disabled by default — bootstrap owns rate). Kept soft if a
/// caller re-enables `apply_fll` so it cannot thrash `ppb` against the boot FLL.
const L1_FLL_GAIN_NUM: i64 = 25; // 0.025 of instantaneous ppb estimate
const L1_FLL_GAIN_DEN: i64 = 1000;
/// Max |Δppb| from one L1 when FLL assist is on.
const L1_FLL_STEP_MAX: i32 = 2_000;
/// Reject L1 phase steps larger than this after first lock (ns).
///
/// Must stay above [`L1_PHASE_FULL_STEP_NS`] so coarse residuals still get a full
/// step, and loose enough for free-run drift before `T_air` is learned. 100 ms is
/// well under one frame, so a wrong-frame association is still rejected.
pub const L1_PHASE_REJECT_NS: i64 = 100_000_000; // 100 ms
/// Soft phase gain while residual is small (1/2). Full step on first lock or
/// |err| ≥ [`L1_PHASE_FULL_STEP_NS`] (coarse recovery).
const L1_PHASE_GAIN_NUM: i64 = 1;
const L1_PHASE_GAIN_DEN: i64 = 2;
/// |phase_err| ≥ this → full (coarse) phase step. Must stay below
/// [`L1_PHASE_REJECT_NS`].
const L1_PHASE_FULL_STEP_NS: i64 = 5_000_000; // 5 ms
/// Frequency-steered locked PI loop (A/322 L1 fixes) with a 1st-order LPF on
/// phase error:
/// `e_f' = (e - e_f) / τ_f`, `f_int' = e_f / τ²`, `f_out = f_int + (2ζ/τ)·e_f`.
///
/// τ ramps from [`PI_TAU_MIN_S`] to `pi_tau_max_s` (default [`PI_TAU_MAX_S`])
/// over [`PI_TAU_RAMP_S`] of locked operation, and `τ_f` scales proportionally
/// (`pi_lpf_s · τ / pi_tau_max_s`).
pub const PI_TAU_MIN_S: f32 = 10.0;
pub const PI_TAU_MAX_S: f32 = 38.0;
pub const PI_LPF_MAX_S: f32 = 8.0;
const PI_TAU_RAMP_S: f32 = 300.0;
const PI_ZETA: f32 = 0.90;
/// Time step used for one fix is clamped to this (s): after a long gap the
/// accumulated phase is mostly TCXO drift, not something to integrate at
/// full weight.
const PI_DT_MAX_S: f32 = 10.0;
/// A fix uses `dt` no longer than this fraction of τ, keeping the integral's
/// per-update gain `Ki·dt²` at or below ~0.5 when fixes are sparse.
const PI_DT_TAU_MAX: f32 = 0.7;
/// Outlier gate: reject a locked fix beyond this many sigma of the recent
/// residuals, with a floor of [`PI_GATE_FLOOR_NS`]. After
/// [`PI_GATE_MAX_REJECTS`] rejects in a row the fix is accepted and τ drops
/// back to the minimum (the phase really moved).
///
/// A fix outside the gate still passes when it sits within half a gate of
/// the previous fix's post-step residual: a steady ramp (the rate is off) is
/// not an outlier, and rejecting it only piles the error into one later fix.
const PI_GATE_SIGMA: f32 = 6.0;
const PI_GATE_FLOOR_NS: f32 = 250.0;
const PI_GATE_MAX_REJECTS: u8 = 8;
/// Largest rate change one locked fix may make (ppb), so a fix carrying several
/// gated fixes' worth of error cannot run the rate away.
const PI_DF_MAX_PPB: f32 = 200.0;
/// The ramp exception in the gate applies only while the residual itself is
/// this small (ns). A bad step leaves consecutive fixes at the same
/// millisecond offset; they must take the phase-only path, not be
/// integrated as a drift (two clamped -200 ppb kicks on Ch 31, Nov 20).
const PI_RAMP_MAX_NS: f32 = 20_000.0;
/// A run of gated fixes with the same sign is a rate error, not noise. When the
/// gate gives up on such a run, the rate moves by this fraction of
/// `error / time since the last used fix`.
const GATE_FLL_GAIN: f32 = 0.5;
/// Clamp on that rate step (ppb).
const GATE_FLL_MAX_PPB: f32 = 2_000.0;
/// Frequency correction clamp. A TCXO is a few ppm; anything near this is
/// a fault, and [`RATE_JUMP_PPB`] pulls it back from the CFO.
const PPB_MAX_UPPB: i64 = 20_000 * 1_000_000;
/// When the CFO-median crystal rate disagrees with `ppb` by more than this,
/// the rate jumps to the median. CFO noise and bias are a few hundred ppb at
/// most; a disagreement of ppm means the loop state is wrong.
pub const RATE_JUMP_PPB: i32 = 2_000;

/// The CFO-median nudge ignores |target − ppb| inside this. One L1's CFO carries
/// ~200 ppb of noise, so a tighter band would fight the phase integral. The nudge
/// still pulls a cold timebase toward the crystal.
pub const CFO_NUDGE_DEAD_PPB: i32 = 200;
/// Max |Δppb| from one median-CFO nudge.
pub const CFO_NUDGE_STEP_PPB: i32 = 15;

/// Ring of CFO-implied ppb. The median is valid once at least five samples
/// are stored (~40 s at the fast L1 cadence).
pub struct PpbMedian {
    buf: [i32; 8],
    len: u8,
    next: u8,
}

impl PpbMedian {
    pub const fn new() -> Self {
        Self {
            buf: [0; 8],
            len: 0,
            next: 0,
        }
    }

    #[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
    pub fn clear(&mut self) {
        self.len = 0;
        self.next = 0;
    }

    fn push(&mut self, v: i32) {
        self.buf[self.next as usize] = v;
        self.next = (self.next + 1) % 8;
        if self.len < 8 {
            self.len += 1;
        }
    }

    /// Median of the stored samples. Even counts use the mean of the two
    /// central values. `None` until five samples have been pushed.
    /// Once the ring is full every slot is valid, so `buf[..len]` is the
    /// whole window both before and after wrap.
    pub fn median(&self) -> Option<i32> {
        if self.len < 5 {
            return None;
        }
        let n = self.len as usize;
        let mut tmp = [0i32; 8];
        tmp[..n].copy_from_slice(&self.buf[..n]);
        for i in 1..n {
            let key = tmp[i];
            let mut j = i;
            while j > 0 && tmp[j - 1] > key {
                tmp[j] = tmp[j - 1];
                j -= 1;
            }
            tmp[j] = key;
        }
        if n % 2 == 1 {
            Some(tmp[n / 2])
        } else {
            let a = tmp[n / 2 - 1] as i64;
            let b = tmp[n / 2] as i64;
            Some(((a + b) / 2) as i32)
        }
    }

    /// Record one CFO sample as TCXO ppb: `cfo_hz / rf_hz × 1e9`.
    /// Fast crystal → LO high → CFO negative → negative ppb, the same sign
    /// as [`Timebase::ppb`]. Drops non-finite CFO, |CFO| > 2 kHz, `rf_hz == 0`,
    /// and |ppb| > 20_000. Returns the stored ppb.
    pub fn push_cfo_hz(&mut self, cfo_hz: f32, rf_hz: u32) -> Option<i32> {
        if !cfo_hz.is_finite() || cfo_hz.abs() > 2_000.0 || rf_hz == 0 {
            return None;
        }
        let ppb = (cfo_hz / (rf_hz as f32) * 1.0e9) as i32;
        if ppb.abs() > 20_000 {
            return None;
        }
        self.push(ppb);
        Some(ppb)
    }
}

/// One absolute timestamp in the 96-bit format.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Time96 {
    pub sec: u32,
    pub frac: u32,
    pub nco: u32,
}

impl Time96 {
    pub const ZERO: Self = Self {
        sec: 0,
        frac: 0,
        nco: 0,
    };

    /// Full phase: `sec·2⁶⁴ + frac·2³² + nco` in units of 2⁻⁶⁴ second.
    #[inline]
    pub fn phase_u128(self) -> u128 {
        ((self.sec as u128) << 64) | ((self.frac as u128) << 32) | (self.nco as u128)
    }

    pub fn from_tai_parts(sec: u32, ms: u16, us: u16, ns: u16) -> Self {
        let ns_total = ms as u64 * 1_000_000 + us as u64 * 1_000 + ns as u64;
        // Map [0, 1e9) ns → frac; keep nco=0 (TAI fields have no finer res).
        let frac = ((ns_total as u128) << 32) / 1_000_000_000u128;
        Self {
            sec,
            frac: frac as u32,
            nco: 0,
        }
    }

    /// Nanoseconds in [0, 1e9) from full phase (frac+nco).
    pub fn subsec_ns(self) -> u32 {
        let sub = ((self.frac as u128) << 32) | (self.nco as u128);
        ((sub * 1_000_000_000u128) >> 64) as u32
    }

    pub fn to_sec_ns(self) -> (u32, u32) {
        (self.sec, self.subsec_ns())
    }

    /// `self - other` in nanoseconds (full 96-bit phase).
    pub fn diff_ns(self, other: Self) -> i64 {
        let d = self.phase_u128() as i128 - other.phase_u128() as i128;
        // d · 1e9 / 2⁶⁴
        ((d * 1_000_000_000) / (1i128 << 64)) as i64
    }

    #[allow(dead_code)]
    pub fn add_frac(&mut self, sec: u32, frac: u32) {
        let (f, c1) = self.frac.overflowing_add(frac);
        self.frac = f;
        let carry = sec + u32::from(c1);
        self.sec = self.sec.wrapping_add(carry);
    }

    /// Advance by `ticks` sysclk using DDS `addend` (same as live NCO).
    pub fn advance_with_addend(&mut self, ticks: u64, addend: u64) {
        if ticks == 0 {
            return;
        }
        let product = addend as u128 * ticks as u128;
        let phase = ((self.frac as u128) << 32) | self.nco as u128;
        let sum = phase + product;
        self.nco = sum as u32;
        self.frac = (sum >> 32) as u32;
        self.sec = self.sec.wrapping_add((sum >> 64) as u32);
    }

    /// Reverse of [`Self::advance_with_addend`] (for stamping a past CYCCNT edge).
    pub fn sub_with_addend(&mut self, ticks: u64, addend: u64) {
        if ticks == 0 {
            return;
        }
        let product = addend as u128 * ticks as u128;
        let phase = self.phase_u128();
        if product >= phase {
            *self = Self::ZERO;
            return;
        }
        let ph = phase - product;
        self.sec = (ph >> 64) as u32;
        self.frac = (ph >> 32) as u32;
        self.nco = ph as u32;
    }

    /// Advance by nominal SI sample intervals (prefer [`Timebase::stamp_sample`]).
    #[allow(dead_code)]
    pub fn add_samples(&mut self, n_samples: u32, sample_hz: u32) {
        if n_samples == 0 || sample_hz == 0 {
            return;
        }
        let units = ((n_samples as u128) << 32) / sample_hz as u128;
        let add_sec = (units >> 32) as u32;
        let add_frac = units as u32;
        self.add_frac(add_sec, add_frac);
    }

    pub fn add_ns(&mut self, ns: i64) {
        if ns == 0 {
            return;
        }
        // Preserve as much fine phase as possible: work in full phase units.
        let mut ph = self.phase_u128() as i128;
        // Δphase = ns * 2⁶⁴ / 1e9
        let dph = (ns as i128 * (1i128 << 64)) / 1_000_000_000;
        ph = ph.saturating_add(dph);
        if ph < 0 {
            ph = 0;
        }
        let ph = ph as u128;
        self.sec = (ph >> 64) as u32;
        self.frac = (ph >> 32) as u32;
        self.nco = ph as u32;
    }

    #[allow(dead_code)]
    pub fn utc_sec(self) -> u32 {
        self.sec.saturating_sub(TAI_UTC_OFFSET_S.unsigned_abs())
    }
}

/// Free-running disciplined timebase (DDS NCO + dual-loop frequency).
pub struct Timebase {
    pub t: Time96,
    pub addend: u64,
    last_cyccnt: u32,
    primed: bool,
    /// Frequency correction in parts per 10⁹ (positive ⇒ run faster than crystal).
    pub ppb: i32,
    /// Last L1 local stamp (for interval / low-gain FLL assist).
    last_l1_local: Time96,
    has_l1: bool,
    /// When true, bootstrap/L1 FLL must not change `ppb` (HoldoverFull).
    pub freeze_ppb: bool,
    /// L1 phase step not yet removed from a bootstrap gap. The next gap is
    /// long by this many ns; that is a time jump, not a rate error.
    fll_step_credit_ns: i64,
    /// `AT+FREERUN`: no phase steps and no rate changes from any loop. L1
    /// fixes are still measured and logged.
    pub free_run: bool,
    /// Integral frequency correction in micro-ppb; free-run holds this rate.
    freq_uppb: i64,
    /// Proportional frequency term in micro-ppb (0 outside locked PI).
    /// Active NCO addend uses `freq_uppb + prop_uppb`.
    prop_uppb: i64,
    /// 1st-order low-pass filtered L1 phase error (ns).
    pi_err_lpf: f32,
    /// Seconds of locked PI operation since lock (τ ramp).
    pi_locked_s: f32,
    /// EMA of |residual| of accepted locked fixes (ns).
    pi_noise_ns: f32,
    pi_rejects: u8,
    /// Locked fixes the gate rejected (log counter).
    pub pi_gated: u32,
    /// Local stamp of the previous CRC-good fix, accepted or not. The PI's
    /// time step runs from here, not from the last accepted fix.
    last_fix_local: Time96,
    has_fix: bool,
    /// Residual the previous fix left after its own phase step (ns), for the
    /// ramp test in the gate. `None` after a reject on `reject_ns` or a reset.
    prev_resid_ns: Option<f32>,
    /// Signs of the current run of gated fixes (bit 0: saw positive, bit 1:
    /// saw negative). Same-sign runs are rate errors.
    gated_signs: u8,
    /// Set once the rate has a real estimate (a PI update, a gate-run rate
    /// step, or a CFO jump/seed). Until then the caller seeds `ppb` from the
    /// CFO median with a small threshold. Never cleared: the rate belongs to
    /// the TCXO, not the station.
    rate_learned: bool,
    /// Set by a rate seed or jump: the next accepted fix takes a full phase step and
    /// no rate update, because error built up under the previous rate is not a rate
    /// error at the new one.
    phase_reset_pending: bool,
    /// Residual the last *used* fix left after its own step (ns). The PI
    /// cap measures how far the residual moved since then.
    last_used_resid_ns: f32,
}

/// Free-run request from the AT handler: 0 none, 1 enter, 2 leave.
#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
static FREE_RUN_REQ: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);

/// Runtime-tunable locked PI parameters (`AT+PI=<tau_s>,<lpf_s>`), in seconds.
static PI_TAU_MAX_CFG: core::sync::atomic::AtomicU16 =
    core::sync::atomic::AtomicU16::new(PI_TAU_MAX_S as u16);
static PI_LPF_CFG: core::sync::atomic::AtomicU16 =
    core::sync::atomic::AtomicU16::new(PI_LPF_MAX_S as u16);

/// Update locked PI parameters on the fly (`AT+PI=<tau_s>,<lpf_s>`).
#[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
pub fn set_pi_params(tau_max_s: u16, lpf_s: u16) {
    PI_TAU_MAX_CFG.store(tau_max_s.clamp(PI_TAU_MIN_S as u16, 200), core::sync::atomic::Ordering::Relaxed);
    PI_LPF_CFG.store(lpf_s.min(60), core::sync::atomic::Ordering::Relaxed);
}

/// Ask the main loop to enter (`true`) or leave free-run.
#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
pub fn request_free_run(on: bool) {
    FREE_RUN_REQ.store(if on { 1 } else { 2 }, core::sync::atomic::Ordering::Relaxed);
}

impl Timebase {
    pub const fn new() -> Self {
        Self {
            t: Time96::ZERO,
            addend: ADDEND_NOM,
            last_cyccnt: 0,
            primed: false,
            ppb: 0,
            last_l1_local: Time96::ZERO,
            has_l1: false,
            freeze_ppb: false,
            fll_step_credit_ns: 0,
            free_run: false,
            freq_uppb: 0,
            prop_uppb: 0,
            pi_err_lpf: 0.0,
            pi_locked_s: 0.0,
            pi_noise_ns: 100.0,
            pi_rejects: 0,
            pi_gated: 0,
            last_fix_local: Time96::ZERO,
            has_fix: false,
            prev_resid_ns: None,
            gated_signs: 0,
            rate_learned: false,
            phase_reset_pending: false,
            last_used_resid_ns: 0.0,
        }
    }

    /// True once the rate has a real estimate (see `rate_learned`).
    pub fn rate_learned(&self) -> bool {
        self.rate_learned
    }

    /// Forget the locked PI's per-fix history (time step, ramp reference,
    /// gate streak, LPF state) and restart its τ ramp. The integral rate is kept.
    fn reset_pi(&mut self) {
        self.pi_locked_s = 0.0;
        self.pi_rejects = 0;
        self.pi_err_lpf = 0.0;
        self.prop_uppb = 0;
        self.has_fix = false;
        self.last_fix_local = Time96::ZERO;
        self.prev_resid_ns = None;
        self.gated_signs = 0;
        self.reprogram_addend();
    }

    /// `(tau_max_s, lpf_s, cur_tau_s, e_lpf_ns, prop_mppb)` for `AT+PI?`.
    #[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
    pub fn pi_info(&self) -> (u16, u16, f32, i32, i64) {
        (
            PI_TAU_MAX_CFG.load(core::sync::atomic::Ordering::Relaxed),
            PI_LPF_CFG.load(core::sync::atomic::Ordering::Relaxed),
            self.pi_tau_s(),
            self.pi_err_lpf as i32,
            self.prop_uppb / 1_000,
        )
    }

    /// Set the rate to `target_ppb` outright (CFO-median recovery). Returns
    /// the change applied. No-op in free-run.
    pub fn jump_rate_ppb(&mut self, target_ppb: i32) -> i32 {
        if self.free_run {
            return 0;
        }
        let before = self.ppb;
        self.prop_uppb = 0;
        self.add_freq_uppb(target_ppb as i64 * 1_000_000 - self.freq_uppb);
        self.reset_pi();
        self.rate_learned = true;
        self.phase_reset_pending = true;
        self.ppb - before
    }

    /// Advance `self.t` to `cyccnt()` at the previous addend, then reprogram
    /// `self.addend` and `self.ppb` from `freq_uppb + prop_uppb`.
    fn reprogram_addend(&mut self) {
        if self.primed {
            self.sync(cyccnt());
        }
        let total = (self.freq_uppb.saturating_add(self.prop_uppb))
            .clamp(-PPB_MAX_UPPB, PPB_MAX_UPPB);
        self.ppb = ((total + total.signum() * 500_000) / 1_000_000) as i32;
        let nom = ADDEND_NOM as i128;
        let corr = nom * total as i128 / 1_000_000_000_000_000;
        self.addend = (nom + corr).max(1) as u64;
    }

    /// Add `d` micro-ppb to the integral frequency correction and reprogram the NCO.
    fn add_freq_uppb(&mut self, d: i64) {
        self.freq_uppb = (self.freq_uppb + d).clamp(-PPB_MAX_UPPB, PPB_MAX_UPPB);
        self.reprogram_addend();
    }

    fn add_ppb(&mut self, d: i32) {
        self.add_freq_uppb(d as i64 * 1_000_000);
    }

    /// Active NCO frequency correction in milli-ppb (integral + proportional).
    #[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
    pub fn freq_mppb(&self) -> i64 {
        self.freq_uppb.saturating_add(self.prop_uppb) / 1_000
    }

    /// Current PI time constant (s), or 0 before the locked loop runs.
    pub fn pi_tau_s(&self) -> f32 {
        if self.pi_locked_s <= 0.0 {
            return 0.0;
        }
        let tau_max = (PI_TAU_MAX_CFG.load(core::sync::atomic::Ordering::Relaxed) as f32).max(PI_TAU_MIN_S);
        PI_TAU_MIN_S + (tau_max - PI_TAU_MIN_S) * (self.pi_locked_s / PI_TAU_RAMP_S).min(1.0)
    }

    fn effective_lpf_s(&self, tau: f32) -> f32 {
        let lpf = PI_LPF_CFG.load(core::sync::atomic::Ordering::Relaxed) as f32;
        let tau_max = (PI_TAU_MAX_CFG.load(core::sync::atomic::Ordering::Relaxed) as f32).max(PI_TAU_MIN_S);
        if lpf <= 0.0 {
            return 0.0;
        }
        lpf * (tau / tau_max).min(1.0)
    }

    /// Recent residual scale (ns, about one sigma).
    pub fn pi_sigma_ns(&self) -> f32 {
        self.pi_noise_ns * 1.25
    }

    /// Apply a pending [`request_free_run`]. Entering drops the proportional
    /// term so free-run holds the pure integral rate `freq_uppb` and returns
    /// `Some((true, 0))`; leaving returns `Some((false, 0))`.
    #[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
    pub fn service_free_run(&mut self) -> Option<(bool, i32)> {
        match FREE_RUN_REQ.swap(0, core::sync::atomic::Ordering::Relaxed) {
            1 if !self.free_run => {
                self.prop_uppb = 0;
                self.pi_err_lpf = 0.0;
                self.reprogram_addend();
                self.free_run = true;
                Some((true, 0))
            }
            2 if self.free_run => {
                self.free_run = false;
                self.pi_err_lpf = 0.0;
                self.prop_uppb = 0;
                Some((false, 0))
            }
            _ => None,
        }
    }

    /// Drop the post-lock phase gate so the next CRC-good L1 is treated as a first fix
    /// and may snap the epoch. Used on retune, where the previous station's TAI does
    /// not bound the new one.
    #[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
    pub fn clear_l1_gate(&mut self) {
        self.has_l1 = false;
        self.last_l1_local = Time96::ZERO;
        self.fll_step_credit_ns = 0;
        self.reset_pi();
    }


    /// Bootstrap FLL: period error vs learned SI air period.
    ///
    /// `fll_err_ns = ΔT_meas − k·T_air`. Positive ⇒ measured gap long ⇒ NCO fast
    /// ⇒ apply negative ppb. Returns Δppb applied (0 if frozen / invalid / gated).
    ///
    /// Gain 0.025 and a ±1000 ppb clamp, so a cold crystal can still be pulled
    /// in. Callers run this only while acquiring. TimeLock uses the L1 integral,
    /// and L1 holdover leaves `ppb` where that integral put it.
    pub fn bootstrap_fll(&mut self, fll_err_ns: i64, t_air_ns: i64) -> i32 {
        if self.freeze_ppb || self.free_run || t_air_ns <= 0 {
            return 0;
        }
        let dead_ns = (t_air_ns / 5_000_000).max(50);
        let step_max = BOOT_FLL_STEP_MAX;
        if fll_err_ns.abs() <= dead_ns {
            return 0;
        }
        // Instantaneous rate error (ppb): −(e/T)·1e9
        let u = (-fll_err_ns as i128 * 1_000_000_000) / t_air_ns as i128;
        let stepped = (u * BOOT_FLL_GAIN_NUM as i128) / BOOT_FLL_GAIN_DEN as i128;
        let step = stepped.clamp(-(step_max as i128), step_max as i128) as i32;
        if step == 0 {
            return 0;
        }
        self.add_ppb(step);
        step
    }

    /// Step `ppb` toward `target_ppb` by at most `step_max`, and only when
    /// the error is outside `deadband_ppb`. Returns the applied Δppb.
    pub fn nudge_ppb(&mut self, target_ppb: i32, deadband_ppb: i32, step_max: i32) -> i32 {
        if self.freeze_ppb || self.free_run || step_max <= 0 {
            return 0;
        }
        let err = target_ppb as i64 - self.ppb as i64;
        if err.abs() <= deadband_ppb as i64 {
            return 0;
        }
        let step = err.clamp(-(step_max as i64), step_max as i64) as i32;
        if step == 0 {
            return 0;
        }
        self.add_ppb(step);
        step
    }

    /// Sparse L1 discipline: phase, plus a slow rate integral once locked.
    ///
    /// - **Phase**: when `apply_phase`, step by **½ residual** while acquiring
    ///   so sparse L1 does not overshoot. Once `rate_locked` and the residual
    ///   is under [`L1_PHASE_FULL_STEP_NS`], step by **1/5**. Full step on
    ///   first lock or |err| ≥ [`L1_PHASE_FULL_STEP_NS`].
    /// - **Rate**: when `rate_locked`, the step was fractional, and
    ///   |err| < 20 µs, `ppb += clamp(phase_ns/200, ±20)`. That integral does
    ///   not credit the bootstrap gap (it does not jump the timebase). The
    ///   L1 FLL (`apply_fll`) stays available on the acquire path and is
    ///   ignored while `rate_locked`, so the two cannot both move `ppb`.
    ///
    /// `reject_ns`: max |residual| accepted after the first L1. Pass
    /// [`L1_PHASE_REJECT_NS`] in steady state; use a wider gate during
    /// acquisition (before `T_air`) so the 2nd L1 is not discarded by open-loop
    /// crystal drift.
    ///
    /// Returns `(phase_err_ns, interval_ns, freq_step_ppb, accepted)`.
    /// `phase_err_ns` is residual **before** the step (for logging).
    /// `freq_step_ppb` is the integral (or the L1 FLL) applied this call.
    pub fn discipline_l1(
        &mut self,
        tai: Time96,
        t_local: Time96,
        cal_delay_ns: i64,
        apply_phase: bool,
        apply_fll: bool,
        reject_ns: i64,
        rate_locked: bool,
    ) -> (i64, i64, i32, bool) {
        let phase_err = Time96::diff_ns(tai, t_local) - cal_delay_ns;

        // Always report inter-L1 interval when we have a prior (logging).
        let mut interval_ns = 0i64;
        if self.has_l1 {
            interval_ns = Time96::diff_ns(t_local, self.last_l1_local);
        }

        // Time since the previous CRC-good fix, whether or not it was used.
        let fix_dt_ns = if self.has_fix {
            Time96::diff_ns(t_local, self.last_fix_local)
        } else {
            0
        };
        self.last_fix_local = t_local;
        self.has_fix = true;
        let prev_resid = self.prev_resid_ns.take();

        // Reject absurd residuals after first lock (caller may also gate).
        let reject = self.has_l1 && phase_err.abs() > reject_ns;
        if reject {
            return (phase_err, interval_ns, 0, false);
        }

        // Full step on the first fix and on coarse residuals.
        let coarse =
            !self.has_l1 || phase_err.abs() >= L1_PHASE_FULL_STEP_NS || self.phase_reset_pending;
        let steer = apply_phase && !self.free_run;
        let pi = steer && rate_locked && !coarse && !self.freeze_ppb;
        if !rate_locked || coarse {
            self.pi_locked_s = 0.0;
            self.pi_rejects = 0;
            self.pi_err_lpf = 0.0;
            if self.prop_uppb != 0 {
                self.prop_uppb = 0;
                self.reprogram_addend();
            }
        }
        // Stamps after a phase step at this fix are later by the step, so the
        // next fix's ramp reference is this residual minus the step.
        let mut resid_after = phase_err as f32;

        let mut freq_step = 0i32;
        let step_ns = if !steer {
            0i64
        } else if coarse {
            phase_err
        } else if pi {
            let e = phase_err as f32;
            let gate = (PI_GATE_SIGMA * self.pi_sigma_ns()).max(PI_GATE_FLOOR_NS);
            let ramp = e.abs() <= PI_RAMP_MAX_NS
                && prev_resid.is_some_and(|p| (e - p).abs() <= 0.5 * gate);
            let mut exhausted = false;
            if e.abs() > gate && !ramp {
                self.gated_signs |= if e >= 0.0 { 1 } else { 2 };
                if self.pi_rejects < PI_GATE_MAX_REJECTS {
                    self.pi_rejects += 1;
                    self.pi_gated = self.pi_gated.wrapping_add(1);
                    // Nothing stepped: the next fix is compared with this one.
                    self.prev_resid_ns = Some(e);
                    return (phase_err, interval_ns, 0, false);
                }
                // Persistently off: the phase moved. Take the phase, leave the
                // rate (this error built up over several fixes and would be a
                // runaway rate kick), and restart the τ ramp.
                exhausted = true;
            }
            self.pi_rejects = 0;
            let same_sign = self.gated_signs == 1 || self.gated_signs == 2;
            self.gated_signs = 0;
            if exhausted {
                // A same-sign run is the rate walking the phase away: measure
                // it over the time since the last used fix and take half.
                // Mixed signs are outliers or a phase jump: phase only.
                if same_sign && interval_ns > 0 {
                    let t_s = interval_ns as f32 * 1e-9;
                    let df_ppb =
                        (GATE_FLL_GAIN * e / t_s).clamp(-GATE_FLL_MAX_PPB, GATE_FLL_MAX_PPB);
                    let df_uppb = (df_ppb * 1.0e6) as i64;
                    self.add_freq_uppb(df_uppb);
                    freq_step = ((df_uppb + df_uppb.signum() * 500_000) / 1_000_000) as i32;
                    self.rate_learned = true;
                }
                self.pi_locked_s = 0.0;
                self.pi_err_lpf = 0.0;
                if self.prop_uppb != 0 {
                    self.prop_uppb = 0;
                    self.reprogram_addend();
                }
                resid_after = 0.0;
                phase_err
            } else {
                // A ramp fix's noise is its change from the last fix, not its
                // offset (which only says the rate is still settling).
                let sample = match prev_resid {
                    Some(p) if e.abs() > gate => (e - p).abs(),
                    _ => e.abs(),
                };
                self.pi_noise_ns += (sample.min(gate) - self.pi_noise_ns) / 64.0;
                let dt = if fix_dt_ns > 0 {
                    (fix_dt_ns as f32 * 1e-9).clamp(0.05, PI_DT_MAX_S)
                } else {
                    0.5
                };
                if self.pi_locked_s <= 0.0 {
                    self.pi_locked_s = 1e-3;
                    self.pi_err_lpf = e;
                }
                let tau = self.pi_tau_s();
                let dt_k = dt.min(PI_DT_TAU_MAX * tau);
                // 1st-order LPF on phase error.
                let lpf_tau = self.effective_lpf_s(tau);
                let e_use = if lpf_tau > 0.01 {
                    let alpha = 1.0 - libm::expf(-dt / lpf_tau);
                    self.pi_err_lpf += alpha * (e - self.pi_err_lpf);
                    self.pi_err_lpf
                } else {
                    self.pi_err_lpf = e;
                    e
                };
                // Integral term: e_use / τ² · dt (ns/s = ppb; ×1e6 → µppb).
                // Guard against drought windup when fixes were absent >2 s.
                let since_s = (interval_ns.max(0) as f32 * 1e-9).max(dt);
                let moved = (e - self.last_used_resid_ns).abs();
                let df_cap = if since_s > 2.0 {
                    PI_DF_MAX_PPB.min((moved / since_s).max(e.abs() / since_s))
                } else {
                    PI_DF_MAX_PPB
                };
                let df_ppb = (e_use * dt_k / (tau * tau)).clamp(-df_cap, df_cap);
                let df_uppb = (df_ppb * 1.0e6) as i64;
                // Proportional frequency term (ppb → µppb).
                let f_prop_ppb =
                    ((2.0 * PI_ZETA / tau) * e_use).clamp(-PI_DF_MAX_PPB, PI_DF_MAX_PPB);
                self.prop_uppb = (f_prop_ppb * 1.0e6) as i64;
                self.add_freq_uppb(df_uppb);
                freq_step = ((df_uppb + df_uppb.signum() * 500_000) / 1_000_000) as i32;
                self.rate_learned = true;
                self.pi_locked_s += dt;
                resid_after = e;
                0i64
            }
        } else {
            ((phase_err as i128 * L1_PHASE_GAIN_NUM as i128) / L1_PHASE_GAIN_DEN as i128) as i64
        };

        if !pi {
            resid_after = phase_err as f32 - step_ns as f32;
        }
        self.prev_resid_ns = Some(resid_after);
        if steer {
            self.last_used_resid_ns = resid_after;
        }

        if steer && step_ns != 0 {
            self.t.add_ns(step_ns);
            // Next bootstrap stamp is later by step_ns. The FLL must not
            // read that jump as a long frame and slow the NCO.
            self.fll_step_credit_ns = self.fll_step_credit_ns.saturating_add(step_ns);
        }

        if !rate_locked && apply_fll && !self.freeze_ppb && !self.free_run && self.has_l1 {
            if interval_ns > 1_000_000_000 && interval_ns < 300_000_000_000 {
                let fe = (phase_err as i128 * 1_000_000_000) / interval_ns as i128;
                let stepped = (fe * L1_FLL_GAIN_NUM as i128) / L1_FLL_GAIN_DEN as i128;
                freq_step =
                    stepped.clamp(-(L1_FLL_STEP_MAX as i128), L1_FLL_STEP_MAX as i128) as i32;
                self.add_ppb(freq_step);
            }
        }

        if steer {
            self.phase_reset_pending = false;
            self.last_l1_local = {
                let mut t = t_local;
                if step_ns != 0 {
                    t.add_ns(step_ns);
                }
                t
            };
            self.has_l1 = true;
        }
        (phase_err, interval_ns, freq_step, true)
    }

    /// Nanoseconds of L1 phase step sitting in the next bootstrap gap.
    /// Call once per gap measurement; a rejected gap still consumes it.
    pub fn take_fll_step_credit(&mut self) -> i64 {
        let credit = self.fll_step_credit_ns;
        self.fll_step_credit_ns = 0;
        credit
    }

    #[allow(dead_code)]
    pub fn now(&mut self, cyccnt: u32) -> Time96 {
        self.sync(cyccnt);
        self.t
    }

    /// Reconstruct Time96 at a past Core0 CYCCNT (e.g. a PPS-in edge).
    ///
    /// Syncs to *now*, then walks the NCO backward by `(now − edge)` ticks so
    /// the edge is not double-counted if the timebase already advanced past it.
    pub fn stamp_at_cyccnt(&mut self, edge: u32) -> Time96 {
        let now = cyccnt();
        self.sync(now);
        let dt = now.wrapping_sub(edge) as u64;
        // Reject absurd deltas (stale edge / CYCCNT wrap confusion): >1 s.
        if dt > SYS_HZ {
            return self.t;
        }
        let mut t = self.t;
        t.sub_with_addend(dt, self.addend);
        t
    }

    /// Reconstruct Time96 at `edge` relative to an already-synced `now_cyc`.
    /// Handles both past edges (`dt >= 0`) and freshly-latched edges that
    /// arrived right after `now_cyc` (`dt < 0`). Returns `None` if `|dt| > 1 s`.
    #[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
    #[inline]
    pub fn stamp_at_cyccnt_synced(&self, now_cyc: u32, edge: u32) -> Option<Time96> {
        let dt = now_cyc.wrapping_sub(edge) as i32;
        if dt.unsigned_abs() > (SYS_HZ as u32) {
            return None;
        }
        let mut t = self.t;
        if dt >= 0 {
            t.sub_with_addend(dt as u64, self.addend);
        } else {
            t.advance_with_addend((-dt) as u64, self.addend);
        }
        Some(t)
    }

    /// Signed distance from `t` to the nearest whole TAI second (ps), rounded
    /// to nearest picosecond. Positive ⇒ after the second boundary (external
    /// late vs our PPS epoch).
    #[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
    pub fn nearest_second_residual_ps(t: Time96) -> i64 {
        let sub = ((t.frac as u64) << 32) | (t.nco as u64);
        let signed = sub as i64;
        let prod = (signed as i128) * 1_000_000_000_000i128;
        let half = 1i128 << 63;
        let rounded = if prod >= 0 {
            (prod + half) >> 64
        } else {
            -((-prod + half) >> 64)
        };
        rounded as i64
    }

    pub fn sync(&mut self, cyccnt: u32) {
        if !self.primed {
            self.last_cyccnt = cyccnt;
            self.primed = true;
            return;
        }
        let dt = cyccnt.wrapping_sub(self.last_cyccnt) as u64;
        self.last_cyccnt = cyccnt;
        if dt > 0 {
            self.advance_cycles(dt);
        }
    }

    pub fn advance_cycles(&mut self, n: u64) {
        self.t.advance_with_addend(n, self.addend);
    }

    /// Stamp a work-rate sample index relative to capture start.
    ///
    /// `sample_idx` is the index in the 6.25 Msps / packed-word domain.
    /// L1D_time passes the CP leading edge (`stamp_index`).
    ///
    /// Converts index → **sysclk ticks** at the crystal (same domain as CYCCNT
    /// and PIO ADC), then advances with the **current NCO addend**.
    pub fn stamp_sample(&self, t_cap: Time96, sample_idx: usize) -> Time96 {
        let work = board::WORK_RATE_HZ as u128;
        let sys = SYS_HZ as u128;
        // Exact for SYS % WORK == 0 (150e6 / 6.25e6 = 24).
        let sample_ticks = (sample_idx as u128) * sys / work;
        let ticks = CAPTURE_TO_FIRST_SAMPLE_TICKS as u128 + sample_ticks;
        let mut t = t_cap;
        t.advance_with_addend(ticks as u64, self.addend);
        t
    }

    /// A-part start (`p0_idx`) — **not** the L1D_time reference (use peak/CP).
    #[allow(dead_code)]
    pub fn stamp_p0(&self, t_cap: Time96, p0_idx: usize) -> Time96 {
        self.stamp_sample(t_cap, p0_idx)
    }

    /// Sysclk cycles for one SI second at the current NCO addend.
    pub fn cycles_per_second(&self) -> u64 {
        let addend = self.addend.max(1);
        ((1u128 << 64) / addend as u128) as u64
    }

    /// `(cycles_until_edge, next_tai_sec)` for the next whole-second boundary,
    /// rounded to the nearest sysclk cycle.
    pub fn cycles_to_next_second(&self) -> (u64, u32) {
        let phase = ((self.t.frac as u64) << 32) | self.t.nco as u64;
        let addend = self.addend.max(1) as u128;
        let next_sec = self.t.sec.wrapping_add(1);
        let remain_phase: u128 = if phase == 0 {
            1u128 << 64
        } else {
            (0u64.wrapping_sub(phase)) as u128
        };
        let cycles = ((remain_phase + (addend >> 1)) / addend) as u64;
        (cycles.max(1), next_sec)
    }

    /// Sysclk cycles from `self.t` to whole TAI second `target_sec`, rounded to
    /// the nearest cycle. Returns `None` if `target_sec` is in the past or more
    /// than 4 seconds ahead.
    pub fn cycles_to_tai_sec(&self, target_sec: u32) -> Option<u32> {
        let target_ph = (target_sec as u128) << 64;
        let cur_ph = self.t.phase_u128();
        if target_ph <= cur_ph {
            return None;
        }
        let dph = target_ph - cur_ph;
        if dph > (4u128 << 64) {
            return None;
        }
        let addend = self.addend.max(1) as u128;
        let cycles = (dph + (addend >> 1)) / addend;
        if cycles > u32::MAX as u128 {
            return None;
        }
        Some(cycles as u32)
    }

    #[allow(dead_code)]
    pub fn next_utc_sec(&self) -> u32 {
        let (_, next_tai) = self.cycles_to_next_second();
        next_tai.saturating_sub(TAI_UTC_OFFSET_S.unsigned_abs())
    }
}

impl Default for Timebase {
    fn default() -> Self {
        Self::new()
    }
}

pub fn enable_cyccnt(dcb: &mut cortex_m::peripheral::DCB, dwt: &mut cortex_m::peripheral::DWT) {
    dcb.enable_trace();
    dwt.enable_cycle_counter();
}

/// Enable this core's DWT CYCCNT without needing PAC handles (for Core1).
/// Each M33 has its own DWT — Core0's enable does **not** start Core1's counter.
pub fn enable_cyccnt_this_core() {
    // DEMCR.TRCENA
    const DEMCR: *mut u32 = 0xE000_EDFC as *mut u32;
    // DWT_CTRL.CYCCNTENA
    const DWT_CTRL: *mut u32 = 0xE000_1000 as *mut u32;
    unsafe {
        let demcr = core::ptr::read_volatile(DEMCR);
        core::ptr::write_volatile(DEMCR, demcr | (1 << 24));
        let ctrl = core::ptr::read_volatile(DWT_CTRL);
        core::ptr::write_volatile(DWT_CTRL, ctrl | 1);
    }
}

#[inline]
pub fn cyccnt() -> u32 {
    unsafe { core::ptr::read_volatile(0xE000_1004 as *const u32) }
}
