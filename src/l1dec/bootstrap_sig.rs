// Derived from gr-atsc3, Copyright 2021-2023 Ron Economos.
// SPDX-License-Identifier: GPL-3.0-or-later

//! Bootstrap signaling decode → `preamble_structure` (A/321).
//!
//! Runs at board rate (6.25 Msps): extract four A-parts, resample to 2048 at
//! 6.144 Msps, FFT × conj(ref), IFFT peak → cyclic shifts → Gray-mapped bytes.

use core::f32::consts::PI;

use num_complex::Complex32;

use super::bootstrap_refs_meta::{BOOT_FFT, BOOT_REFS_I16, BOOT_SYMS, N_OCCUPIED, OCCUPIED};
use super::fft::fft_inplace;
use super::ofdm;
use super::trig;
use crate::detect;

/// A-part start offsets @ 6.25 Msps relative to symbol-0 A-part (`p0_idx`).
/// Host A_OFFSETS @ 6.144 `[0, 3576, 6648, 9720]` × (6.25/6.144), rounded:
/// 3637.70→3638, 6762.70→6763, 9887.70→9888. All three non-zero offsets share
/// the same +0.30-sample rounding residual, so it cancels in the relative shifts
/// the signaling reads. (Detection's `SYM01_SPACING`=3640 is a separate ±24-tol
/// gate constant and need not match this.)
const A_OFF_6250: [usize; 4] = [0, 3638, 6763, 9888];

/// Board → bootstrap rate scale for resampling A-parts.
const BOARD: f32 = 6_250_000.0;
const BOOT_RATE: f32 = 6_144_000.0;

fn ref_c(sym: usize, bin: usize) -> Complex32 {
    let base = (sym * BOOT_FFT + bin) * 4;
    let re = i16::from_le_bytes([BOOT_REFS_I16[base], BOOT_REFS_I16[base + 1]]) as f32 / 16384.0;
    let im =
        i16::from_le_bytes([BOOT_REFS_I16[base + 2], BOOT_REFS_I16[base + 3]]) as f32 / 16384.0;
    Complex32::new(re, im)
}

fn reversebits(mut b: u8) -> u8 {
    b = (b & 0xF0) >> 4 | (b & 0x0F) << 4;
    b = (b & 0xCC) >> 2 | (b & 0x33) << 2;
    b = (b & 0xAA) >> 1 | (b & 0x55) << 1;
    b
}

fn inv_gray_code_cyclic_shift(shift: u32) -> u8 {
    let m = |n: i32| ((shift >> n) & 1) as u8;
    let mut b = 0u8;
    b |= m(10);
    for j in 1..8i32 {
        let bj = m(10 - j) ^ m(11 - j);
        b |= bj << j;
    }
    b
}

/// In-place inverse FFT (conjugate → forward → conjugate, no 1/N — peak only).
fn ifft_inplace(buf: &mut [Complex32]) {
    for c in buf.iter_mut() {
        *c = c.conj();
    }
    fft_inplace(buf);
    for c in buf.iter_mut() {
        *c = c.conj();
    }
}

/// Resample one A-part from board-rate capture into `out` (len BOOT_FFT).
///
/// The derotation is an f32 rotator stepped with the source index. A fresh
/// `libm::sinf`/`cosf` of `w * (start + j)` is software f64 on every sample.
fn resample_apart(words: &[u32], start: usize, cfo_hz: f32, out: &mut [Complex32]) {
    let scale = BOARD / BOOT_RATE; // samples of board per bootstrap sample
    let w = -2.0 * PI * cfo_hz / BOARD;
    let step = trig::cis_f32(w);
    // Phase of board sample `start + rot_j`.
    let mut rot = trig::cis_f32(w * start as f32);
    let mut rot_j = 0usize;
    for k in 0..BOOT_FFT {
        let src = k as f32 * scale;
        let j = src as usize;
        let f = src - j as f32;
        let j0 = start + j;
        let j1 = start + j + 1;
        if j1 >= words.len() {
            out[k] = Complex32::new(0.0, 0.0);
            continue;
        }
        while rot_j < j {
            rot *= step;
            rot_j += 1;
        }
        let a = detect::mix_word(words[j0]);
        let b = detect::mix_word(words[j1]);
        let c = (a * (1.0 - f) + b * f) * rot;
        out[k] = c;
    }
}

/// Symbol-0 matched-filter peak must clear this peak/mean before it times the stamp.
/// Same bar as [`Signaling::is_valid`].
pub const ZC_MIN_QUALITY: f32 = 12.0;
/// Search this many bootstrap samples (~10.4 µs) before the strongest tap for
/// an earlier arrival. The on-air second path sits near 6 µs.
const ZC_LEAD_LOOKBACK: usize = 64;
/// Reject a lag farther than this from `p0` (~15.6 µs). Past that the slice
/// is not the A-part the cyclic-prefix detector named.
const ZC_MAX_ABS_LAG: f32 = 96.0;
/// First-arrival power threshold is the larger of this fraction of the peak
/// and `ZC_NOISE_K` times the mean bin. At low peak/mean the noise term wins
/// and the stamp stays on the strongest tap.
const ZC_PEAK_FRAC: f32 = 0.25;
const ZC_NOISE_K: f32 = 10.0;
/// A/321 part C. The first bootstrap sample is this many 6.144 MHz samples
/// before the start of part A.
const PREFIX_BOOT: f32 = 520.0;

/// Decode absolute cyclic shift of one A-part vs bootstrap symbol `sym`.
/// Returns (shift, peak/mean quality).
///
/// On return `a` holds the unnormalized IFFT of `FFT(slice) * conj(ref)`.
fn decode_shift(sym: usize, a: &mut [Complex32], work: &mut [Complex32]) -> (i32, f32) {
    // FFT(a)
    work.copy_from_slice(a);
    fft_inplace(work);
    // prod = FFT(a) * conj(ref) on occupied bins only
    for c in a.iter_mut() {
        *c = Complex32::new(0.0, 0.0);
    }
    for i in 0..N_OCCUPIED {
        let k = OCCUPIED[i] as usize;
        a[k] = work[k] * ref_c(sym, k).conj();
    }
    ifft_inplace(a);
    let mut peak = 0.0f32;
    let mut peak_i = 0usize;
    let mut sum = 0.0f32;
    for (i, v) in a.iter().enumerate() {
        let m = v.re * v.re + v.im * v.im;
        sum += m;
        if m > peak {
            peak = m;
            peak_i = i;
        }
    }
    let mean = sum / BOOT_FFT as f32;
    let q = if mean > 0.0 { peak / mean } else { 0.0 };
    (peak_i as i32, q)
}

#[inline]
fn pwr_at(a: &[Complex32], i: usize) -> f32 {
    let v = a[i];
    v.re * v.re + v.im * v.im
}

/// Three-point parabolic offset of a peak, in bins, clamped to ±0.5.
fn parabolic_delta(y0: f32, y1: f32, y2: f32) -> f32 {
    let denom = y0 - 2.0 * y1 + y2;
    if denom.abs() < 1.0e-20 {
        return 0.0;
    }
    (0.5 * (y0 - y2) / denom).clamp(-0.5, 0.5)
}

fn accept_lag(lag: f32) -> Option<f32> {
    if lag.is_finite() && lag.abs() <= ZC_MAX_ABS_LAG {
        Some(lag)
    } else {
        None
    }
}

/// Symbol-0 path lags (fractional bootstrap samples). `lag[0]` is the stamp's
/// choice: the first arrival above [`ZC_PEAK_FRAC`] of the
/// strongest tap; `lag[1..n]` are alternate paths for core 0 to choose from
/// against the timebase's prediction. `n == 0` is an abstain.
///
/// `a` is the IFFT from [`decode_shift`]. Bin `m` (signed into −N/2..N/2)
/// is how many 6.144 MHz samples part A starts after the sliced window:
/// `FFT(rx) * conj(ref)` peaks where the reference is delayed by `m`.
///
/// On a two-path channel with the early path near the first-arrival threshold,
/// `lag[0]` can flip between paths, or only the later path survives a fade.
/// Alternates therefore use a lower threshold ([`ZC_ALT_PEAK_FRAC`]), in this
/// order: the strongest tap if not `lag[0]`, the earliest path before `lag[0]`,
/// then the strongest of the rest.
#[derive(Clone, Copy, Debug)]
pub struct ZcTaps {
    pub n: u8,
    pub lag: [f32; ZC_MAX_TAPS],
}

/// Candidate paths reported per capture.
pub const ZC_MAX_TAPS: usize = 3;
/// Alternate-path threshold: this fraction of the strongest tap, and
/// `ZC_ALT_NOISE_K` times the mean bin.
const ZC_ALT_PEAK_FRAC: f32 = 0.10;
const ZC_ALT_NOISE_K: f32 = 5.0;

fn cir_taps(a: &[Complex32]) -> ZcTaps {
    let none = ZcTaps {
        n: 0,
        lag: [f32::NAN; ZC_MAX_TAPS],
    };
    let n = a.len();
    if n == 0 {
        return none;
    }
    let mut peak = 0.0f32;
    let mut peak_i = 0usize;
    let mut sum = 0.0f32;
    for i in 0..n {
        let m = pwr_at(a, i);
        sum += m;
        if m > peak {
            peak = m;
            peak_i = i;
        }
    }
    let mean = sum / n as f32;
    if mean <= 0.0 || peak / mean < ZC_MIN_QUALITY {
        return none;
    }
    let thresh = (peak * ZC_PEAK_FRAC).max(mean * ZC_NOISE_K);
    let alt_thresh = (peak * ZC_ALT_PEAK_FRAC).max(mean * ZC_ALT_NOISE_K);
    // Local maxima above the alternate threshold, earliest first. The
    // strongest tap (step 0) is always one of them and always last.
    let mut idx = [0usize; ZC_LEAD_LOOKBACK + 1];
    let mut cnt = 0usize;
    for step in (0..=ZC_LEAD_LOOKBACK).rev() {
        let i = (peak_i + n - step) % n;
        let m = pwr_at(a, i);
        if m < alt_thresh {
            continue;
        }
        let prev = pwr_at(a, (i + n - 1) % n);
        let next = pwr_at(a, (i + 1) % n);
        if m >= prev && m >= next {
            idx[cnt] = i;
            cnt += 1;
        }
    }
    if cnt == 0 {
        idx[0] = peak_i;
        cnt = 1;
    }
    let cands = &idx[..cnt];
    // Primary: first above the first-arrival threshold (the strongest tap
    // always qualifies, so this exists).
    let p = cands
        .iter()
        .position(|&i| pwr_at(a, i) >= thresh)
        .unwrap_or(cnt - 1);
    let mut pick = [cands[p]; ZC_MAX_TAPS];
    let mut k = 1usize;
    let take = |i: usize, pick: &mut [usize; ZC_MAX_TAPS], k: &mut usize| {
        if *k < ZC_MAX_TAPS && !pick[..*k].contains(&i) {
            pick[*k] = i;
            *k += 1;
        }
    };
    take(cands[cnt - 1], &mut pick, &mut k);
    if p > 0 {
        take(cands[0], &mut pick, &mut k);
    }
    let mut rest: Option<usize> = None;
    for (t, &i) in cands.iter().enumerate() {
        if t == p || pick[..k].contains(&i) {
            continue;
        }
        if rest.map_or(true, |r| pwr_at(a, i) > pwr_at(a, r)) {
            rest = Some(i);
        }
    }
    if let Some(r) = rest {
        take(r, &mut pick, &mut k);
    }
    let mut out = none;
    for (t, &path_i) in pick[..k].iter().enumerate() {
        let y0 = pwr_at(a, (path_i + n - 1) % n);
        let y1 = pwr_at(a, path_i);
        let y2 = pwr_at(a, (path_i + 1) % n);
        let mut bin = path_i as i32;
        if bin >= (n as i32) / 2 {
            bin -= n as i32;
        }
        out.lag[t] = bin as f32 + parabolic_delta(y0, y1, y2);
    }
    out.n = k as u8;
    out
}

/// Symbol-0 lag relative to `p0_idx`, one correlation at `cfo_hz`.
///
/// Used when preamble mode is already known and [`decode_signaling`] does not run.
/// `cfo_hz` is the physical baseband offset in hertz (pilot prior, or raw CP-phase
/// when there is no prior). A weak or far peak returns `None` and the caller
/// keeps the cyclic-prefix stamp.
///
/// Returns the first-arrival lag and up to two alternate path lags (NaN where
/// absent), all relative to `p0_idx` in 6.144 MHz samples.
pub fn symbol0_lags(
    words: &[u32],
    p0_idx: usize,
    cfo_hz: f32,
    scratch: &mut [Complex32],
) -> (Option<f32>, [f32; ZC_MAX_TAPS - 1]) {
    let mut alt = [f32::NAN; ZC_MAX_TAPS - 1];
    let need = p0_idx + ((BOOT_FFT as f32 * BOARD / BOOT_RATE) as usize) + 4;
    if words.len() < need || scratch.len() < BOOT_FFT * 2 {
        return (None, alt);
    }
    let (a, rest) = scratch.split_at_mut(BOOT_FFT);
    let (w, _) = rest.split_at_mut(BOOT_FFT);
    resample_apart(words, p0_idx, cfo_hz, a);
    let _ = decode_shift(0, a, w);
    let t = cir_taps(a);
    if t.n == 0 {
        return (None, alt);
    }
    for k in 1..t.n as usize {
        alt[k - 1] = accept_lag(t.lag[k]).unwrap_or(f32::NAN);
    }
    (accept_lag(t.lag[0]), alt)
}

/// Nanoseconds to add to the cyclic-prefix leading-edge stamp so it lands on
/// the first sample of symbol 0 (start of part C).
///
/// `lag_boot` is the fractional part-A lag relative to `p0_idx`, in 6.144 MHz
/// samples. `None` means keep the cyclic-prefix edge.
pub fn stamp_correction_ns(p0_idx: usize, stamp_index: usize, lag_boot: f32) -> Option<i64> {
    if !lag_boot.is_finite() {
        return None;
    }
    let scale = BOARD / BOOT_RATE;
    let c_start = p0_idx as f32 + (lag_boot - PREFIX_BOOT) * scale;
    let delta_samp = c_start - stamp_index as f32;
    // 50 µs at 6.25 Msps. A real lag stays well inside this.
    const MAX_DELTA_SAMP: f32 = 312.5;
    if !delta_samp.is_finite() || delta_samp.abs() > MAX_DELTA_SAMP {
        return None;
    }
    Some(libm::roundf(delta_samp * (1.0e9 / BOARD)) as i64)
}

/// ATSC 3.0 (A/321 major 0) 6 MHz post-bootstrap rate: `N=2` → 6.912 Msps.
pub const BSR_ATSC3_6MHZ: u8 = 2;

/// A/321 Table 6.3: `min_time_to_next` index 0..30 → T_min milliseconds.
/// Index 31 shall not be indicated; its nominal edge (5700 ms) is only the
/// exclusive end of index 30.
const MIN_TIME_TO_NEXT_MS: [u16; 31] = [
    50, 100, 150, 200, 250, 300, 350, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300, 1500,
    1700, 1900, 2100, 2300, 2500, 2700, 2900, 3300, 3700, 4100, 4500, 4900, 5300,
];

/// T_min (ms) for a 5-bit `min_time_to_next` index. `None` for the illegal 31.
#[inline]
pub const fn min_time_to_next_ms(idx: u8) -> Option<u16> {
    if (idx as usize) < MIN_TIME_TO_NEXT_MS.len() {
        Some(MIN_TIME_TO_NEXT_MS[idx as usize])
    } else {
        None
    }
}

/// Exclusive end of the search window (ms). Index 30 ends at the unsignaled 5700 ms.
#[inline]
pub const fn min_time_to_next_hi_ms(idx: u8) -> Option<u16> {
    match min_time_to_next_ms(idx) {
        None => None,
        Some(_) if idx == 30 => Some(5700),
        Some(_) => min_time_to_next_ms(idx + 1),
    }
}

/// Post-bootstrap sample rate (Hz) from A/321 major-0 `bsr_coefficient` N: `(N+16)×0.384 MHz`.
#[inline]
pub const fn bsr_hz(n: u8) -> u32 {
    (n as u32 + 16) * 384_000
}

/// Result of bootstrap signaling decode (A/321 §6.1.1 symbol-1/2/3 fields).
#[derive(Clone, Copy, Debug)]
pub struct Signaling {
    pub signal: [u8; 3],
    pub min_quality: f32,
    pub preamble_structure: u8,
    /// Symbol-0 first-arrival lag relative to the caller's `p0_idx`, in
    /// 6.144 MHz samples. NaN when the correlator abstains.
    pub zc_lag: f32,
    /// Alternate symbol-0 path lags (same reference), NaN where absent.
    pub zc_alt: [f32; ZC_MAX_TAPS - 1],
    /// 5-bit `min_time_to_next` index (0..31). 31 is illegal.
    pub min_time_idx: u8,
    /// T_min milliseconds (0 if index is illegal).
    pub min_time_ms: u16,
    /// Exclusive window end milliseconds (0 if index is illegal).
    pub min_time_hi_ms: u16,
    /// 7-bit `bsr_coefficient` (`ea_wake_up_2` stripped from `signal[1]`).
    pub bsr_coefficient: u8,
}

impl Signaling {
    fn from_bytes(signal: [u8; 3], min_quality: f32, zc_lag: f32) -> Self {
        // Symbol 1, MSB first: ea_wake_up_1, min_time_to_next[4:0], system_bandwidth[1:0].
        let min_time_idx = (signal[0] >> 2) & 0x1F;
        let (min_time_ms, min_time_hi_ms) = match min_time_to_next_ms(min_time_idx) {
            Some(t) => (t, min_time_to_next_hi_ms(min_time_idx).unwrap_or(t)),
            None => (0, 0),
        };
        Self {
            signal,
            min_quality,
            preamble_structure: signal[2],
            zc_lag,
            zc_alt: [f32::NAN; ZC_MAX_TAPS - 1],
            min_time_idx,
            min_time_ms,
            min_time_hi_ms,
            // Symbol 2, MSB first: ea_wake_up_2, bsr_coefficient[6:0].
            bsr_coefficient: signal[1] & 0x7F,
        }
    }

    /// Rate + next-bootstrap window are usable (independent of preamble_structure).
    #[inline]
    pub fn timing_valid(self) -> bool {
        self.bsr_coefficient == BSR_ATSC3_6MHZ
            && self.min_time_idx < 31
            && self.min_quality > ZC_MIN_QUALITY
    }

    pub fn is_valid(self) -> bool {
        // Mask `ea_wake_up_2` (bit 7 of symbol 2). Requiring `signal[1] == 2`
        // rejects a legal BSR N=2 whenever EAS wake is set.
        self.timing_valid() && self.preamble_structure < 160
    }
}

/// Decode `preamble_structure` from a board-rate capture with symbol-0 A at `p0_idx`.
///
/// `scratch` must hold at least `2 * BOOT_FFT` Complex32 (reused CELLS workspace).
pub fn decode_signaling(
    words: &[u32],
    p0_idx: usize,
    cfo_hz: f32,
    scratch: &mut [Complex32],
) -> Option<Signaling> {
    let need = p0_idx + A_OFF_6250[3] + ((BOOT_FFT as f32 * BOARD / BOOT_RATE) as usize) + 4;
    if words.len() < need || scratch.len() < BOOT_FFT * 2 {
        return None;
    }

    // Need two equal 2048-sample buffers (A-part + FFT work), not "rest of CELLS".
    let (a, rest) = scratch.split_at_mut(BOOT_FFT);
    let (w, _) = rest.split_at_mut(BOOT_FFT);

    let mut abs_shift = [0i32; BOOT_SYMS];
    let mut quality = [0.0f32; BOOT_SYMS];
    let mut zc_lag = f32::NAN;
    let mut zc_alt = [f32::NAN; ZC_MAX_TAPS - 1];

    // CFO de-alias + fine search. The CP-phase coarse is unambiguous only within
    // ±period/2 (~±1500 Hz); at UHF the crystal/LO offset can exceed that and
    // alias by a full period, so `cfo_hz` may be a whole period off. Period-aware
    // unwrap maps wrap-zone principal values to the outer alias (e.g. −1.15 kHz
    // → +1.85 kHz), then probe ±k·period aliases and keep the one whose symbol-0
    // ZC decode is cleanest (peak/mean quality), with a host-matched ±1.5 kHz fine
    // sweep inside each. This mirrors `ofdm::capture_to_cells` — the gate must
    // not fail on a channel the downstream L1 OFDM path could otherwise recover.
    //
    // Residual CFO is often only hundreds of Hz, but CP-plateau peak can
    // sit a few samples off the true A-part start (multipath / in-band ENCODE
    // spur). After CFO, a cheap ±dt refine on symbol-0 recovers that.
    let period = ofdm::bootstrap_cfo_period_hz();
    let base = ofdm::prefer_unwrapped_coarse(cfo_hz);
    // Phase 1: pick the alias. Prefer outer first (alias 0 = period-unwrapped
    // base, then +P, −P, …) so a near-tie in quality lands on the physical fold.
    // Aliases are ~period (3 kHz) apart — far wider than the fine window — so one
    // symbol-0 decode per center reliably identifies the right one without a full
    // fine sweep at each.
    let mut best_center = base;
    let mut best_qc = -1.0f32;
    for alias in [0i32, 1, -1, 2, -2] {
        let center = base + alias as f32 * period;
        resample_apart(words, p0_idx, center, a);
        let (_, q) = decode_shift(0, a, w);
        // Strict > keeps the earlier (outer-preferring) alias on a near-tie.
        if q > best_qc {
            best_qc = q;
            best_center = center;
        }
    }
    // Phase 2: host-matched ±1.5 kHz fine sweep (100 Hz) around the chosen alias.
    let mut best_cfo = best_center;
    let mut best_q0 = -1.0f32;
    for step in -15..=15i32 {
        let cfo = best_center + step as f32 * 100.0;
        resample_apart(words, p0_idx, cfo, a);
        let (_, q) = decode_shift(0, a, w);
        if q > best_q0 {
            best_q0 = q;
            best_cfo = cfo;
        }
    }
    // Phase 3: fine A-part timing. CP peak → p0 = peak+CP_LEN is robust for
    // partner gating but can sit a few samples off the ZC-aligned A start.
    // Relative signaling *should* cancel a common dt, yet absolute ZC peak/mean
    // collapses when the slice is off — and random abs peaks make s[*] garbage.
    let mut best_p0 = p0_idx;
    const DT_TRY: [isize; 9] = [0, -1, 1, -2, 2, -4, 4, -8, 8];
    for &dt in &DT_TRY {
        let p = if dt < 0 {
            p0_idx.saturating_sub((-dt) as usize)
        } else {
            p0_idx.saturating_add(dt as usize)
        };
        if p == best_p0 && dt != 0 {
            continue;
        }
        let need_p = p + A_OFF_6250[3] + ((BOOT_FFT as f32 * BOARD / BOOT_RATE) as usize) + 4;
        if words.len() < need_p {
            continue;
        }
        resample_apart(words, p, best_cfo, a);
        let (_, q) = decode_shift(0, a, w);
        if q > best_q0 {
            best_q0 = q;
            best_p0 = p;
        }
    }

    for sym in 0..BOOT_SYMS {
        let start = best_p0 + A_OFF_6250[sym];
        resample_apart(words, start, best_cfo, a);
        let (s, q) = decode_shift(sym, a, w);
        // `a` is symbol 0's impulse response only until the next resample.
        if sym == 0 {
            let t = cir_taps(a);
            if t.n > 0 {
                let dt_boot = (best_p0 as f32 - p0_idx as f32) * (BOOT_RATE / BOARD);
                if let Some(combined) = accept_lag(dt_boot + t.lag[0]) {
                    zc_lag = combined;
                    for k in 1..t.n as usize {
                        zc_alt[k - 1] = accept_lag(dt_boot + t.lag[k]).unwrap_or(f32::NAN);
                    }
                }
            }
        }
        abs_shift[sym] = s;
        quality[sym] = q;
    }

    let mut signal = [0u8; 3];
    for i in 0..3 {
        let rel = (abs_shift[i] - abs_shift[i + 1]).rem_euclid(BOOT_FFT as i32);
        signal[i] = reversebits(inv_gray_code_cyclic_shift(rel as u32));
    }
    let min_q = quality.iter().cloned().fold(f32::INFINITY, f32::min);
    let mut out = Signaling::from_bytes(signal, min_q, zc_lag);
    out.zc_alt = zc_alt;
    // Always return the attempt so the caller can USB-log q / s[3] on weak fails.
    // Validity is [`Signaling::is_valid`] (BSR N=2 with EAS bit masked, ps<160, q>12).
    if !out.is_valid() {
        let dt = best_p0 as i32 - p0_idx as i32;
        defmt::info!(
            "l1dec: boot sig weak q={=f32} s=[{=u8},{=u8},{=u8}] bsr={=u8} tmin={=u16}ms cfo={=f32} dt={=i32} qsym=[{=f32},{=f32},{=f32},{=f32}]",
            min_q,
            signal[0],
            signal[1],
            signal[2],
            out.bsr_coefficient,
            out.min_time_ms,
            best_cfo,
            dt,
            quality[0],
            quality[1],
            quality[2],
            quality[3]
        );
    }
    Some(out)
}
