//! Software DPLL for ATSC 3.0 frame timing + absolute TAI offset.
//!
//! Loop A (rate): bootstrap gaps vs learned `T_air` while acquiring. In
//! TimeLock the L1 phase integral owns `ppb`, with a CFO median nudge only
//! beyond 200 ppb. L1 holdover leaves `ppb` frozen.
//! Loop B (offset): sparse L1 TAI vs stamped boot → absolute phase step.
//!
//! `T_air` (true SI frame period) is **per station** — learned from L1 ΔTAI/k,
//! never a permanent hardcoded setpoint. `NOMINAL_FRAME_US` is only a cold seed
//! for the schedule filter and a wide gap prior.

use crate::timebase::Time96;

/// Cold-seed schedule period (µs). Not the FLL reference.
pub const NOMINAL_FRAME_US: f32 = 246_444.0;

/// Wide prior for raw inter-hit gaps before `T_avg` is stable (ns).
/// Must cover multi-frame free-run misses as well as short frames.
const GAP_PRIOR_LO_NS: i64 = 40_000_000; // 40 ms
const GAP_PRIOR_HI_NS: i64 = 30_000_000_000; // 30 s (short free-run can gap long)

/// Plausible single-frame period band used when unwrapping a cold gap (ns).
const PERIOD_LO_NS: i64 = 80_000_000; // 80 ms (reject spur/false dense free-run)
const PERIOD_HI_NS: i64 = 600_000_000; // 600 ms

/// Gaps shorter than this are treated as same-frame re-detects (µs).
/// Free-run CAP is ~15 ms; keep well above that so twin peaks in one hunt
/// cycle do not advance `last_hit`.
const DUP_GAP_US: i64 = 80_000; // 80 ms

/// Max frames to unwrap on a multi-frame miss (free-run / sched miss can gap long).
const K_MAX: i64 = 64;

/// Fractional tolerance on k·T_ref for accepting a gap.
const GAP_TOL_FRAC: f32 = 0.15;

/// Bootstrap stamps retained while the frame period is still unconfirmed.
const HIST_CAP: usize = 8;
/// A stamp lies on a candidate grid when it is within this of k·T (µs).
/// Real frame residuals are sub-millisecond; a wrong harmonic misses by more.
const PERIOD_HIT_TOL_US: i64 = 2_000;
/// Mean |residual| above this is a forced fit, not a common period.
const PERIOD_MEAN_OK_US: i64 = 400;
/// Largest frame count tried when factoring a multi-second span.
const K_SOLVE_MAX: i64 = 160;

#[derive(Clone, Copy)]
struct PeriodCand {
    nin: u32,
    mean_us: i64,
    span_us: u64,
    t_us: i64,
}

impl PeriodCand {
    /// More inliers win. A similar fit then prefers the longer span, and a
    /// half-frame harmonic loses to the longer period.
    fn beats(self, other: Self) -> bool {
        if self.nin != other.nin {
            return self.nin > other.nin;
        }
        if self.mean_us + 500 < other.mean_us {
            return true;
        }
        if other.mean_us + 500 < self.mean_us {
            return false;
        }
        if self.span_us + 1_000 < other.span_us {
            return false;
        }
        if other.span_us + 1_000 < self.span_us {
            return true;
        }
        self.t_us > other.t_us
    }
}

fn same_period(a: i64, b: i64) -> bool {
    let scale = a.max(b).max(1);
    (a - b).abs().saturating_mul(50) <= scale
}

/// True when `a` and `b` are the same period or an integer multiple (half-frame).
fn harmonic_period(a: i64, b: i64) -> bool {
    if a <= 0 || b <= 0 {
        return false;
    }
    let (lo, hi) = if a < b { (a, b) } else { (b, a) };
    let k = div_round_nearest(hi, lo);
    if k < 2 {
        return same_period(a, b);
    }
    (hi - k.saturating_mul(lo)).abs().saturating_mul(50) <= hi
}

fn div_round_nearest(dt: i64, t: i64) -> i64 {
    if t <= 0 {
        return 0;
    }
    if dt >= 0 {
        (dt + t / 2) / t
    } else {
        -(((-dt) + t / 2) / t)
    }
}

/// IIR alpha for period filters (higher = faster).
const ALPHA_T_AVG: f32 = 0.08;

/// Capture lead before predicted p0 (µs).
///
/// Must leave room after p0 for the partner CP (≈582 µs) inside the track
/// buffer (`CAPTURE_WORDS` = 15_360 ≈ 2.46 ms @ 6.25 Msps). lead=2 ms put the
/// partner past the buffer end → track never paired → RELOCK thrash. lead=1.2 ms
/// leaves ~0.7 ms after the partner for schedule jitter.
pub const CAPTURE_LEAD_US: u64 = 1_200;

/// Accepted bootstrap gap measurement (Time96 domain).
#[derive(Clone, Copy, Debug)]
pub struct GapMeas {
    /// Raw measured gap (ns).
    pub gap_ns: i64,
    /// Nearest integer frames (k ≥ 1).
    pub k: u32,
    /// Single-frame period estimate = gap/k (ns).
    pub period_ns: i64,
    /// FLL error vs `T_air` when valid: gap − k·T_air (ns). Else 0.
    pub fll_err_ns: i64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LockState {
    /// No bootstrap hits yet.
    Cold,
    /// Frame period tracking; bootstrap FLL if `T_air_valid`.
    RateLock,
    /// Absolute TAI from at least one quality L1.
    TimeLock,
    /// Had TimeLock; L1 stale — keep bootstrap FLL, no L1 phase steps.
    HoldoverL1,
    /// Bootstrap lost — freeze NCO ppb (caller).
    HoldoverFull,
}

#[derive(Clone, Copy)]
pub struct FrameDpll {
    /// Filtered inter-bootstrap interval for scheduling (µs, TIMER domain).
    pub t_frame_us: f32,
    /// Measured single-frame period in Time96 (ns). Crystal-tainted SI.
    pub t_avg_ns: i64,
    /// True air frame period in SI (ns). Learned from L1 ΔTAI/k.
    pub t_air_ns: i64,
    /// `t_air_ns` calibrated from at least one L1 pair.
    pub t_air_valid: bool,
    /// Diagnostic: (T_avg − T_ref) / T_ref × 1e6. T_ref is T_air if valid, else the seed.
    pub ppm: f32,
    /// MCU timer ticks (µs) of last accepted hit (schedule only).
    pub last_hit_us: u64,
    pub n_hits: u32,
    pub n_rejected: u32,
    pub n_period: u32,
    /// Absolute lock state.
    pub lock: LockState,
    /// Runtime RF/IF/cable delay (ns), subtracted in the phase residual.
    pub cal_delay_ns: i64,
    /// Last phase residual (TAI − local − cal) nanoseconds.
    pub offset_ns: i64,
    /// Last bootstrap stamp (96-bit).
    pub last_t_p0: Time96,
    pub has_t_p0: bool,
    /// Last L1 TAI applied (quality fix).
    pub last_tai: Time96,
    pub has_tai: bool,
    pub n_l1: u32,
    /// A/321 `min_time_to_next` T_min (µs). 0 if not yet decoded.
    pub min_time_us: u32,
    /// Exclusive end of the next-same-version bootstrap window (µs).
    pub min_time_hi_us: u32,
    /// Set when tracking shows the signaled window does not hold the station's
    /// period; ignored until the next retune. A/321 `min_time_to_next` is only a
    /// minimum.
    pub min_time_distrusted: bool,
    /// 7-bit `bsr_coefficient` (`0xFF` = unknown).
    pub bsr_coefficient: u8,
    /// Recent bootstrap stamps (µs) used to solve T before the schedule arms.
    /// Hunt detect is slower than a short `min_time_to_next` bin, so the
    /// confirming stamps are often many frames apart.
    hist: [u64; HIST_CAP],
    hist_len: u8,
}

impl FrameDpll {
    pub const fn new() -> Self {
        Self {
            t_frame_us: NOMINAL_FRAME_US,
            t_avg_ns: (NOMINAL_FRAME_US as i64) * 1000,
            t_air_ns: (NOMINAL_FRAME_US as i64) * 1000,
            t_air_valid: false,
            ppm: 0.0,
            last_hit_us: 0,
            n_hits: 0,
            n_rejected: 0,
            n_period: 0,
            lock: LockState::Cold,
            cal_delay_ns: 0,
            offset_ns: 0,
            last_t_p0: Time96::ZERO,
            has_t_p0: false,
            last_tai: Time96::ZERO,
            has_tai: false,
            n_l1: 0,
            min_time_us: 0,
            min_time_hi_us: 0,
            min_time_distrusted: false,
            bsr_coefficient: 0xFF,
            hist: [0; HIST_CAP],
            hist_len: 0,
        }
    }

    /// True once A/321 `min_time_to_next` has supplied a search window.
    #[inline]
    pub fn has_min_time(&self) -> bool {
        !self.min_time_distrusted
            && self.min_time_us >= 50_000
            && self.min_time_hi_us > self.min_time_us
    }

    /// Latch bootstrap signaling: next-bootstrap window + BSR coefficient.
    ///
    /// Does not touch `t_frame_us`. That value is the cold unwrap prior
    /// ([`NOMINAL_FRAME_US`] until a gap is measured). The window midpoint is
    /// another legal harmonic inside a 50 ms bin; seeding it locks the 2.5 ms
    /// track window onto the wrong grid.
    pub fn apply_boot_sig(&mut self, min_ms: u16, hi_ms: u16, bsr: u8) {
        if min_ms < 50 || hi_ms <= min_ms {
            return;
        }
        self.min_time_us = min_ms as u32 * 1000;
        self.min_time_hi_us = hi_ms as u32 * 1000;
        self.bsr_coefficient = bsr;
    }

    fn period_lo_ns(&self) -> i64 {
        if self.has_min_time() {
            (self.min_time_us as i64 - 25_000).max(40_000) * 1000
        } else {
            PERIOD_LO_NS
        }
    }

    /// Upper bound on a single-frame period. The signalled `min_time_to_next`
    /// bin is a minimum (A/321), so it only raises the lower bound; see
    /// `solve_bootstrap_period`.
    fn period_hi_ns(&self) -> i64 {
        PERIOD_HI_NS
    }

    fn dup_gap_us(&self) -> i64 {
        if self.has_min_time() {
            (self.min_time_us as i64 / 2).clamp(20_000, DUP_GAP_US)
        } else {
            DUP_GAP_US
        }
    }

    /// Reference period for k-unwrap: learned T_air if valid, else T_avg.
    fn t_ref_ns(&self) -> i64 {
        if self.t_air_valid {
            self.t_air_ns.max(1)
        } else {
            self.t_avg_ns.max(1)
        }
    }

    fn update_ppm(&mut self) {
        let ref_ns = if self.t_air_valid {
            self.t_air_ns
        } else {
            (NOMINAL_FRAME_US as i64) * 1000
        };
        if ref_ns > 0 {
            self.ppm = (self.t_avg_ns - ref_ns) as f32 / ref_ns as f32 * 1.0e6;
        }
    }

    /// Bootstrap FLL ppm relative to learned T_air (NaN-ish large if invalid).
    pub fn boot_ppm(&self) -> f32 {
        if !self.t_air_valid || self.t_air_ns <= 0 {
            return 0.0;
        }
        (self.t_avg_ns - self.t_air_ns) as f32 / self.t_air_ns as f32 * 1.0e6
    }

    /// Update schedule only (`last_hit_us`) without touching period/ppm.
    pub fn touch_schedule(&mut self, t_us: u64) {
        self.last_hit_us = t_us;
        if self.n_hits == 0 {
            self.n_hits = 1;
        }
    }

    /// Cold multi-frame unwrap: pick k∈[1,K_MAX] so period=gap/k is in the
    /// plausible single-frame band.
    ///
    /// Score by `|gap − k·target|` (not `|gap/k − target|`): a free-run 2·T hit
    /// (≈492 ms with T≈246) must map to k=2, but a true long single frame
    /// (≈354 ms) must stay k=1 — nearest-period scoring wrongly preferred
    /// 177 ms half-frames for those. Multi-frame gaps beyond PERIOD_HI use the
    /// same rule (not largest period — that once picked 587 ms from 11.7 s).
    fn unwrap_cold_gap_ns(&self, gap_ns: i64, prior_ns: i64) -> Option<(u32, i64)> {
        if gap_ns < GAP_PRIOR_LO_NS || gap_ns > GAP_PRIOR_HI_NS {
            return None;
        }
        let lo = self.period_lo_ns();
        let hi = self.period_hi_ns();
        // Stay on the nominal prior when it sits in the band. The window
        // midpoint is a different harmonic (225 vs 242.7 ms on [200, 250)).
        let nominal_ns = (NOMINAL_FRAME_US as i64) * 1000;
        let target = if prior_ns >= lo && prior_ns <= hi {
            prior_ns
        } else {
            nominal_ns.clamp(lo, hi)
        };
        let mut best: Option<(u32, i64, i64)> = None; // k, period, |gap - k*target|
        let k_hi = if gap_ns <= hi {
            4i64 // in-band: only small k
        } else {
            K_MAX
        };
        for k in 1..=k_hi {
            let period = gap_ns / k;
            if period < lo || period > hi {
                continue;
            }
            let err = (gap_ns - k * target).abs();
            let better = match best {
                None => true,
                // Lower k on a tie → prefer single-frame when equally plausible.
                Some((bk, _, be)) => err < be || (err == be && (k as u32) < bk),
            };
            if better {
                best = Some((k as u32, period, err));
            }
        }
        best.map(|(k, p, _)| (k, p))
    }

    /// Accept/unwrap a measured gap against `T_ref`.
    fn try_unwrap_gap(&self, gap_ns: i64) -> Option<(u32, i64)> {
        if gap_ns <= 0 {
            return None;
        }
        // Cold: do not assume k=1 — free-run often lands on 2–3 frame gaps.
        if self.n_period == 0 {
            let prior = if self.t_avg_ns > 0 {
                self.t_avg_ns
            } else {
                (NOMINAL_FRAME_US as i64) * 1000
            };
            return self.unwrap_cold_gap_ns(gap_ns, prior);
        }
        let t_ref = self.t_ref_ns();
        let k = ((gap_ns as f64 / t_ref as f64) + 0.5) as i64;
        if k < 1 || k > K_MAX {
            return None;
        }
        let expected = k * t_ref;
        let tol = (t_ref as f32 * GAP_TOL_FRAC * k as f32) as i64;
        if (gap_ns - expected).abs() > tol {
            return None;
        }
        let period = gap_ns / k;
        if period < self.period_lo_ns() || period > self.period_hi_ns() {
            return None;
        }
        Some((k as u32, period))
    }

    /// True once two consistent inter-bootstrap periods have been measured.
    /// One gap is not enough — free-run often yields a bogus 1.5-frame span
    /// (e.g. 416 ms when true T≈250 ms) that locks the schedule into thrash.
    #[inline]
    pub fn schedule_ready(&self) -> bool {
        self.n_period >= 2
    }

    fn push_hist(&mut self, t_us: u64) {
        let n = self.hist_len as usize;
        if n == HIST_CAP {
            self.hist.copy_within(1..HIST_CAP, 0);
            self.hist[HIST_CAP - 1] = t_us;
        } else {
            self.hist[n] = t_us;
            self.hist_len = self.hist_len.saturating_add(1);
        }
    }

    /// Period (ns) from the retained stamps, or `None` until they agree.
    ///
    /// One long gap fits many k within the `min_time_to_next` window, so every legal
    /// k is scored against every retained stamp, including non-neighbors. A stamp
    /// 50 ms off the grid is an outlier and need not fit.
    fn solve_bootstrap_period(&self) -> Option<i64> {
        let n = self.hist_len as usize;
        if n < 3 {
            return None;
        }
        // A/321 `min_time_to_next` only bounds the period from below, and stations may
        // signal a bin well under their real period. Treating it as a floor lets
        // `beats` prefer the longest of equally good harmonics. (If only two-frame gaps
        // were ever seen this resolves to 2x the period; tracking and L1 still work.)
        let (lo, hi) = if self.has_min_time() {
            (self.min_time_us as i64, self.period_hi_ns() / 1000 + 1)
        } else {
            (self.period_lo_ns() / 1000, self.period_hi_ns() / 1000 + 1)
        };
        if lo <= 0 || hi <= lo {
            return None;
        }
        let hits = &self.hist[..n];
        let mut best: Option<PeriodCand> = None;
        let mut rival: Option<PeriodCand> = None;
        for i in 0..n {
            for j in (i + 1)..n {
                let gap = hits[j].wrapping_sub(hits[i]) as i64;
                if gap < lo {
                    continue;
                }
                let k_hi = (gap / lo).min(K_SOLVE_MAX);
                for k in 1..=k_hi {
                    let t = gap / k;
                    if t < lo || t >= hi {
                        continue;
                    }
                    let mut nin = 0u32;
                    let mut err_sum = 0i64;
                    let mut t_min = u64::MAX;
                    let mut t_max = 0u64;
                    for &h in hits {
                        let dt = h.wrapping_sub(hits[i]) as i64;
                        let kk = div_round_nearest(dt, t);
                        let e = (dt - kk.saturating_mul(t)).abs();
                        if e <= PERIOD_HIT_TOL_US {
                            nin += 1;
                            err_sum += e;
                            if h < t_min {
                                t_min = h;
                            }
                            if h > t_max {
                                t_max = h;
                            }
                        }
                    }
                    if nin < 3 {
                        continue;
                    }
                    let cand = PeriodCand {
                        nin,
                        mean_us: err_sum / i64::from(nin),
                        span_us: t_max.wrapping_sub(t_min),
                        t_us: t,
                    };
                    match best {
                        None => best = Some(cand),
                        Some(b) if cand.beats(b) => {
                            if !harmonic_period(b.t_us, cand.t_us) {
                                rival = match rival {
                                    None => Some(b),
                                    Some(r) if b.beats(r) => Some(b),
                                    Some(r) => Some(r),
                                };
                            }
                            best = Some(cand);
                        }
                        Some(b) if !harmonic_period(cand.t_us, b.t_us) => {
                            rival = match rival {
                                None => Some(cand),
                                Some(r) if cand.beats(r) => Some(cand),
                                Some(r) => Some(r),
                            };
                            best = Some(b);
                        }
                        _ => {}
                    }
                }
            }
        }
        let best = best?;
        if best.mean_us > PERIOD_MEAN_OK_US {
            return None;
        }
        if let Some(r) = rival {
            // A different period that fits as many stamps, and about as
            // tightly, is still ambiguous. A half-frame multiple is not.
            if !harmonic_period(r.t_us, best.t_us)
                && r.nin >= best.nin
                && r.mean_us <= best.mean_us + 500
            {
                return None;
            }
        }
        Some(best.t_us.saturating_mul(1000))
    }

    /// Record a bootstrap hit at absolute MCU time `t_us` (schedule + coarse rate).
    /// Prefer [`on_hit_time`] + [`touch_schedule`] for NCO rate.
    ///
    /// Returns the accepted **single-frame** period in µs (after k-unwrap), or
    /// `None` if this hit did not update the period (first hit / rejected gap).
    pub fn on_hit(&mut self, t_us: u64) -> Option<f32> {
        let mut period_out = None;
        if self.n_hits == 0 {
            self.hist_len = 0;
        }
        if self.n_hits > 0 {
            let gap_us = t_us.wrapping_sub(self.last_hit_us) as i64;
            // Dense free-run can re-detect the same bootstrap (or a multipath
            // twin) within one CAP cycle (~15 ms). Do not advance last_hit.
            // A non-positive gap is the same stamp (or a timer glitch).
            if gap_us < self.dup_gap_us() {
                return None;
            }
            let gap_ns = gap_us.saturating_mul(1000);
            if self.n_period < 2 {
                // Keep this stamp even when it is many frames after the
                // previous one, and solve T from the whole set.
                self.push_hist(t_us);
                if let Some(period_ns) = self.solve_bootstrap_period() {
                    let period_us = period_ns as f32 / 1000.0;
                    self.t_frame_us = period_us;
                    self.t_avg_ns = period_ns;
                    self.n_period = 2;
                    self.update_ppm();
                    period_out = Some(self.t_frame_us);
                    if self.lock == LockState::Cold {
                        self.lock = LockState::RateLock;
                    }
                }
            } else if let Some((k, period_ns)) = self.try_unwrap_gap(gap_ns) {
                let period_us = period_ns as f32 / 1000.0;
                let gap_us_f = gap_us as f32;
                // Steady: IIR refine; promote T→2T if we were on a half.
                if k == 1
                    && gap_us_f > 1.7 * self.t_frame_us
                    && gap_us_f < 2.3 * self.t_frame_us
                    && gap_us_f <= (self.period_hi_ns() / 1000) as f32
                {
                    self.t_frame_us = gap_us_f;
                    self.t_avg_ns = gap_ns;
                } else {
                    self.t_frame_us =
                        (1.0 - ALPHA_T_AVG) * self.t_frame_us + ALPHA_T_AVG * period_us;
                    self.t_avg_ns = ((1.0 - ALPHA_T_AVG) * self.t_avg_ns as f32
                        + ALPHA_T_AVG * period_ns as f32)
                        as i64;
                }
                self.n_period = self.n_period.wrapping_add(1);
                self.update_ppm();
                period_out = Some(self.t_frame_us);
                if self.lock == LockState::Cold && self.n_period >= 2 {
                    self.lock = LockState::RateLock;
                }
                let _ = k;
            } else {
                self.n_rejected = self.n_rejected.wrapping_add(1);
                // While free-running for period, ignore mid-range junk gaps so
                // they cannot slide last_hit and chop a true frame (250 ms)
                // into spur pieces. Only long rejected gaps move the stamp.
                if self.n_period < 2 && gap_us < 150_000 {
                    return None;
                }
            }
        } else {
            self.push_hist(t_us);
        }
        self.last_hit_us = t_us;
        self.n_hits = self.n_hits.wrapping_add(1);
        period_out
    }

    /// Record precise 96-bit boot stamp (rate from Time96 gaps). Complements [`on_hit`].
    ///
    /// Returns accepted gap measurement for bootstrap FLL (caller applies NCO).
    pub fn on_hit_time(&mut self, t_p0: Time96) -> Option<GapMeas> {
        let mut out = None;
        if self.has_t_p0 {
            let g = Time96::diff_ns(t_p0, self.last_t_p0);
            if let Some((k, period_ns)) = self.try_unwrap_gap(g) {
                let period_us = period_ns as f32 / 1000.0;
                // First real gap replaces cold seed; later gaps IIR-filter.
                if self.n_period == 0 {
                    self.t_avg_ns = period_ns;
                    self.t_frame_us = period_us;
                } else {
                    let a = ALPHA_T_AVG;
                    self.t_avg_ns =
                        ((1.0 - a) * self.t_avg_ns as f32 + a * period_ns as f32) as i64;
                    self.t_frame_us =
                        (1.0 - ALPHA_T_AVG) * self.t_frame_us + ALPHA_T_AVG * period_us;
                }
                self.n_period = self.n_period.wrapping_add(1);
                self.update_ppm();

                let fll_err = if self.t_air_valid {
                    g - (k as i64) * self.t_air_ns
                } else {
                    0
                };
                out = Some(GapMeas {
                    gap_ns: g,
                    k,
                    period_ns,
                    fll_err_ns: fll_err,
                });
                match self.lock {
                    LockState::Cold => self.lock = LockState::RateLock,
                    LockState::HoldoverFull => {
                        // Bootstrap restored — back to rate lock (caller unfreezes FLL).
                        self.lock = LockState::RateLock;
                    }
                    _ => {}
                }
            } else {
                self.n_rejected = self.n_rejected.wrapping_add(1);
            }
        }
        self.last_t_p0 = t_p0;
        self.has_t_p0 = true;
        out
    }

    /// Snap the period to the frame length L1-Basic signals.
    ///
    /// The hunt's hits are usually two frames apart, so its gaps cannot tell
    /// T from 2T, and a signalled `min_time_to_next` can admit T/2 or 2T/3.
    /// When the track period is an integer multiple or fraction (within
    /// 0.2%) of `frame_ns`, the schedule period, the measured period and a
    /// learned `T_air` are all rescaled by that integer, which keeps the
    /// crystal correction already in them. Returns the factor applied
    /// (`k > 1`: divided by k; `k < -1`: multiplied by |k|), or `None` when
    /// the track already agrees or the ratio is not near an integer.
    pub fn apply_signalled_frame(&mut self, frame_ns: u64) -> Option<i64> {
        if frame_ns == 0 || self.t_frame_us <= 0.0 {
            return None;
        }
        let ratio = self.t_frame_us as f64 * 1000.0 / frame_ns as f64;
        let near = |x: f64, k: f64| (x - k).abs() <= 0.002 * k;
        if near(ratio, 1.0) {
            return None;
        }
        let k = libm::round(ratio);
        if k >= 2.0 && near(ratio, k) {
            let k = k as i64;
            self.t_frame_us /= k as f32;
            self.t_avg_ns /= k;
            if self.t_air_valid {
                self.t_air_ns /= k;
            }
            return Some(k);
        }
        let inv = 1.0 / ratio;
        let m = libm::round(inv);
        if m >= 2.0 && near(inv, m) {
            let m = m as i64;
            self.t_frame_us *= m as f32;
            self.t_avg_ns *= m;
            if self.t_air_valid {
                self.t_air_ns *= m;
            }
            return Some(-m);
        }
        None
    }

    /// Learn / refine `T_air` from two quality L1 TAIs (SI period = ΔTAI / k).
    ///
    /// Call on every accepted L1 after phase step. Uses previous `last_tai`.
    ///
    /// Uses integer math only (no f32 IIR) so sub-ppm `T_air` is not rounded away.
    /// Once valid, requires tighter k-consistency so a bad multipath L1 cannot
    /// yank the FLL reference.
    pub fn learn_t_air(&mut self, tai: Time96) -> Option<i64> {
        if !self.has_tai {
            self.last_tai = tai;
            self.has_tai = true;
            return None;
        }
        let d_tai = Time96::diff_ns(tai, self.last_tai);
        // Need about a second of gap so k is well determined. Keep the older fix as the
        // reference until then, or frequent L1s would never accumulate that gap.
        if (0..1_000_000_000).contains(&d_tai) {
            return None;
        }
        self.last_tai = tai;
        if d_tai < 0 || d_tai > 300_000_000_000 {
            return None;
        }
        let t_ref = self.t_avg_ns.max(1);
        let k = ((d_tai as f64 / t_ref as f64) + 0.5) as i64;
        if k < 1 || k > 2000 {
            return None;
        }
        let expected = k * t_ref;
        // Cold: 2% ok while crystal open-loop. After valid: 0.2% (~2 µs/frame).
        let tol = if self.t_air_valid {
            (expected / 500).max(500_000) // 0.2%, min 0.5 ms
        } else {
            (expected / 50).max(5_000_000)
        };
        if (d_tai - expected).abs() > tol {
            return None;
        }
        let t_hat = d_tai / k;
        if !self.t_air_valid {
            self.t_air_ns = t_hat;
            self.t_air_valid = true;
        } else {
            // Integer IIR α = 1/8 toward t_hat (slower, stabler than f32 α=0.15).
            self.t_air_ns = self.t_air_ns + (t_hat - self.t_air_ns) / 8;
        }
        self.update_ppm();
        Some(self.t_air_ns)
    }

    /// Apply L1 TAI for the **same** frame as `t_p0` (must be frozen at capture).
    ///
    /// Returns `(raw_off_ns, step_ns)`. Step equals raw when accepted.
    /// Records the fix and enters TimeLock. The caller updates NCO rate
    /// (phase integral and CFO nudge once TimeLock is already held, bootstrap
    /// FLL otherwise).
    /// Does **not** update `last_tai` — call [`learn_t_air`] after accept so ΔTAI
    /// is computed against the previous fix.
    pub fn on_l1(&mut self, tai: Time96, t_p0: Time96) -> (i64, i64) {
        let _ = tai;
        let raw = Time96::diff_ns(tai, t_p0) - self.cal_delay_ns;
        self.offset_ns = raw;
        self.n_l1 = self.n_l1.wrapping_add(1);
        self.lock = LockState::TimeLock;
        (raw, raw)
    }

    /// L1 drought: `ppb` stays where the integral left it. Phase servoing waits
    /// for the next accepted fix.
    pub fn enter_holdover_l1(&mut self) {
        if self.lock == LockState::TimeLock {
            self.lock = LockState::HoldoverL1;
        }
    }

    /// Bootstrap lost: freeze frequency (caller freezes ppb updates).
    pub fn enter_holdover_full(&mut self) {
        if matches!(
            self.lock,
            LockState::RateLock | LockState::TimeLock | LockState::HoldoverL1
        ) {
            self.lock = LockState::HoldoverFull;
        }
    }

    /// Bootstrap FLL may run (T_air known, RateLock or TimeLock).
    /// The track loop skips it once the L1 integral is active. HoldoverL1 is
    /// absent: a drought leaves `ppb` where the integral put it.
    pub fn bootstrap_fll_enabled(&self) -> bool {
        self.t_air_valid && matches!(self.lock, LockState::RateLock | LockState::TimeLock)
    }

    /// Absolute TIMER µs to start the next short capture (p0 − lead). Available
    /// after the first hit, using the provisional `t_frame_us`.
    pub fn next_capture_start_us(&self) -> Option<u64> {
        if self.n_hits == 0 {
            return None;
        }
        let period = self.t_frame_us as u64;
        if period < 50_000 {
            return None;
        }
        Some(
            self.last_hit_us
                .wrapping_add(period)
                .wrapping_sub(CAPTURE_LEAD_US),
        )
    }

    /// [`next_capture_start_after`] while the period is still being learned, pushed
    /// one frame later on every other stamp.
    ///
    /// Captures a fixed k frames apart give one repeated gap G, which fits every G/k'
    /// as well as the true period. Alternating k and k+1 frames leaves only T and its
    /// harmonics.
    pub fn learning_capture_start_after(&self, now_us: u64) -> Option<u64> {
        let s = self.next_capture_start_after(now_us)?;
        if self.n_hits >= 2 && self.n_hits % 2 == 0 {
            Some(s.wrapping_add(self.t_frame_us as u64))
        } else {
            Some(s)
        }
    }

    /// Next capture start at or after `now` (skips missed frame slots).
    ///
    /// After a miss, free-running short captures almost never re-hit; advancing
    /// by whole periods keeps the window on the bootstrap grid until a real
    /// hit re-anchors `last_hit_us`.
    pub fn next_capture_start_after(&self, now: u64) -> Option<u64> {
        // No measured period yet: do not look before T_min. One 15 ms CAP
        // cannot cover the bin, and detect is slower than the bin, so past
        // T_max fall through to the nominal grid. Once a period is measured,
        // aim at that period — the bin front is 40 ms early on a 242 ms frame.
        if self.n_period == 0 && self.has_min_time() {
            let horizon = 15_000_000u64; // 15 s wrapping compare
            let earliest = self
                .last_hit_us
                .wrapping_add(self.min_time_us as u64)
                .wrapping_sub(CAPTURE_LEAD_US);
            let latest = self.last_hit_us.wrapping_add(self.min_time_hi_us as u64);
            let to_earliest = earliest.wrapping_sub(now);
            if to_earliest > 100 && to_earliest < horizon {
                return Some(earliest);
            }
            let to_latest = latest.wrapping_sub(now);
            if to_latest < horizon {
                return Some(now);
            }
            // Past the window without a measured period: capture back to back. A grid built
            // from the nominal period may never line up with the station's bootstrap, while
            // free-running cycles sweep the whole frame.
            return Some(now);
        }
        let period = self.t_frame_us as u64;
        let mut start = self.next_capture_start_us()?;
        // Skip deadlines more than 5 ms in the past (window already gone).
        let mut guard = 0u32;
        while now.wrapping_sub(start) < (period * 16) && now.wrapping_sub(start) > 5_000 {
            start = start.wrapping_add(period);
            guard += 1;
            if guard > 32 {
                break;
            }
        }
        Some(start)
    }
}

impl Default for FrameDpll {
    fn default() -> Self {
        Self::new()
    }
}
