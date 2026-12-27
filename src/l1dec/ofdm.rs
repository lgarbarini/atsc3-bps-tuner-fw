// Derived from gr-atsc3, Copyright 2021-2023 Ron Economos.
// SPDX-License-Identifier: GPL-3.0-or-later

//! Preamble OFDM demod for any preamble_structure (8K / 16K / 32K × GI).
//!
//! CAP layout during symbol work:
//! - Front: Complex32[FFT] (2×FFT u32; GI dropped while resampling)
//! - Tail:  i8 IQ packs for one board-rate symbol
//!
//! GI search packs on-the-fly from the ADC capture (mix_word) so the full
//! capture is only overwritten when we stash the symbol i8 packs. The mix
//! is an f32 rotator, not a per-sample `libm` sine.

use core::cell::Cell;
use core::f32::consts::PI;

use num_complex::Complex32;

use super::fft::fft_inplace;
use super::mode::PreambleMode;
use super::ofdm_meta::CP_AMP;
use super::trig;
use crate::detect;

pub const SYSTEM_RATE: u32 = 6_912_000;
pub const BOARD_RATE: u32 = 6_250_000;

/// Crystal / LO budget used to size CFO search (ppm of tuned RF).
/// At 551 MHz → ~11 kHz before the hard cap.
pub const CFO_SEARCH_PPM: f32 = 20.0;
/// Hard half-width of the pilot/GI CFO search (Hz). UHF target ≈ 10 kHz.
pub const CFO_SEARCH_MAX_HZ: f32 = 10_000.0;

fn push_cfo_seed(
    seeds: &mut [f32; 10],
    n: &mut usize,
    c: f32,
    span: f32,
    period: f32,
    min_sep: f32,
) {
    if libm::fabsf(c) > span + period {
        return;
    }
    for i in 0..*n {
        if libm::fabsf(seeds[i] - c) < min_sep {
            return;
        }
    }
    if *n < seeds.len() {
        seeds[*n] = c;
        *n += 1;
    }
}

/// Half-width (Hz) of CFO search at `rf_hz`: `ppm · f / 1e6`, capped at
/// [`CFO_SEARCH_MAX_HZ`]. Scales automatically with channel (VHF smaller, UHF larger).
#[inline]
pub fn cfo_search_span_hz(rf_hz: u32) -> f32 {
    let from_ppm = CFO_SEARCH_PPM * (rf_hz as f32) * 1.0e-6;
    if from_ppm > CFO_SEARCH_MAX_HZ {
        CFO_SEARCH_MAX_HZ
    } else {
        from_ppm
    }
}

/// Bootstrap CP delay-corr alias period @ board rate (≈ 3.0 kHz).
#[inline]
pub fn bootstrap_cfo_period_hz() -> f32 {
    BOARD_RATE as f32 / detect::BOOTSTRAP_DELAY as f32
}

/// Soft GI floor: accept if above this and not edge-spurious.
const GI_MIN: f32 = 0.10;
/// Hard reject below this (noise / no preamble).
const GI_HARD_MIN: f32 = 0.07;
/// Max GI length we accept (board-rate samples). Long GIs use a slow path.
const GI_MAX: usize = 4608;
/// Ring buffer size for the fast GI correlator (saves ~18 KiB vs full GI_MAX).
const GI_RING: usize = 2048;

#[inline]
fn bin(mode: PreambleMode, i: usize) -> usize {
    let fft = mode.fft;
    let active = mode.active();
    let off = i as isize - (active / 2) as isize;
    ((off + fft as isize).rem_euclid(fft as isize)) as usize
}

fn ref_value(mode: PreambleMode, active_i: usize) -> Complex32 {
    let s = if mode.prbs_bit(active_i) == 0 {
        1.0
    } else {
        -1.0
    };
    let amp = if active_i % mode.preamble_dx() == 0 {
        mode.pilot_amp()
    } else {
        CP_AMP
    };
    Complex32::new(amp * s, 0.0)
}

#[inline]
fn cnorm(c: Complex32) -> f32 {
    super::trig::sqrtf(c.re * c.re + c.im * c.im)
}

#[inline]
fn carg(c: Complex32) -> f32 {
    libm::atan2f(c.im, c.re)
}

#[inline]
fn load_c(words: &[u32], i: usize) -> Complex32 {
    Complex32::new(
        f32::from_bits(words[2 * i]),
        f32::from_bits(words[2 * i + 1]),
    )
}

#[inline]
fn store_c(words: &mut [u32], i: usize, c: Complex32) {
    words[2 * i] = c.re.to_bits();
    words[2 * i + 1] = c.im.to_bits();
}

#[inline]
fn pack_i8(c: Complex32) -> u16 {
    let re = libm::roundf(c.re).clamp(-127.0, 127.0) as i8 as u8 as u16;
    let im = libm::roundf(c.im).clamp(-127.0, 127.0) as i8 as u8 as u16;
    re | (im << 8)
}

#[inline]
fn unpack_i8(p: u16) -> Complex32 {
    Complex32::new((p as u8) as i8 as f32, ((p >> 8) as u8) as i8 as f32)
}

#[inline]
fn store_i8_pair(words: &mut [u32], base: usize, idx: usize, c: Complex32) {
    let p = pack_i8(c);
    let widx = base + idx / 2;
    if idx % 2 == 0 {
        words[widx] = (words[widx] & 0xFFFF_0000) | (p as u32);
    } else {
        words[widx] = (words[widx] & 0x0000_FFFF) | ((p as u32) << 16);
    }
}

#[inline]
fn load_i8_pair(words: &[u32], base: usize, idx: usize) -> Complex32 {
    let w = words[base + idx / 2];
    let p = if idx % 2 == 0 {
        w as u16
    } else {
        (w >> 16) as u16
    };
    unpack_i8(p)
}

/// Coarse CFO (Hz) from bootstrap CP delay-and-correlate at `peak_index`.
pub fn bootstrap_coarse_cfo(words: &[u32], peak_index: usize) -> f32 {
    let d = detect::BOOTSTRAP_DELAY;
    let l = detect::CORR_WINDOW;
    let n = words.len();
    if n < d + l + 1 || peak_index >= n {
        return 0.0;
    }
    const HALF: usize = 12;
    let s_lo = peak_index.saturating_sub(HALF);
    let s_hi = (peak_index + HALF).min(n.saturating_sub(d + l));
    if s_lo > s_hi {
        return 0.0;
    }
    let mut p_sum = Complex32::new(0.0, 0.0);
    for s in s_lo..=s_hi {
        let mut p = Complex32::new(0.0, 0.0);
        for m in 0..l {
            let a = detect::mix_word(words[s + m]);
            let b = detect::mix_word(words[s + m + d]);
            p += a.conj() * b;
        }
        p_sum += p;
    }
    let cfo_k = BOARD_RATE as f32 / (2.0 * PI * d as f32);
    carg(p_sum) * cfo_k
}

/// Period-aware map of **principal** bootstrap CP-phase CFO → cold prior / search base.
///
/// **Only for raw delay-corr output** in (−P/2, +P/2] (P ≈ 3 kHz). Do not pass
/// pilot-refined or already-unwrapped CFO — that would re-wrap it.
///
/// A true LO offset past ±P/2 aliases into the principal interval (e.g. +1.85 kHz
/// → −1.15 kHz). Min-magnitude among period aliases always keeps the principal
/// value and is wrong for those cases — so when |c| sits in the wrap-ambiguity
/// zone we prefer the **outer** alias `c ± P` (still inside `span_hz`).
///
/// Edge fraction ≈ 0.67·(P/2) ≈ 1.0 kHz: unwraps UHF offsets of (~−1.15 kHz →
/// +1.85 kHz) while leaving typical crystal residuals (~+0.95 kHz) alone.
/// Shared with [`bootstrap_sig`] and L1 so boot-sig / GI / pilot start on the
/// same fold.
#[inline]
pub fn prefer_unwrapped_coarse(c: f32) -> f32 {
    prefer_unwrapped_coarse_for_span(c, CFO_SEARCH_MAX_HZ)
}

/// Like [`prefer_unwrapped_coarse`], but clamp the outer alias to `span_hz`
/// (ppm·RF budget for the tuned channel).
pub fn prefer_unwrapped_coarse_for_span(c: f32, span_hz: f32) -> f32 {
    if !c.is_finite() {
        return c;
    }
    let period = bootstrap_cfo_period_hz();
    let half = 0.5 * period;
    // Soft wrap zone. Must stay above typical in-zone residuals (~0.95 kHz on
    // the crystal board) and below |wrapped|  (~1.15 kHz).
    const EDGE_FRAC: f32 = 0.67;
    if c.abs() < EDGE_FRAC * half {
        return c;
    }
    // Only unwrap principal-range values. Already-outer CFOs (|c| > P/2) are
    // left alone so a warm pilot prior is never re-wrapped.
    if c.abs() > half + 1.0 {
        return c;
    }
    let outer = if c >= 0.0 { c - period } else { c + period };
    if outer.is_finite() && outer.abs() <= span_hz {
        outer
    } else {
        c
    }
}

/// One sample of `e^{-j w n}`, then advance the rotator to sample `n + 1`.
#[inline(always)]
fn mix_spin(words: &[u32], idx: usize, rot: &mut Complex32, step: Complex32) -> Complex32 {
    let c = detect::mix_word(words[idx]) * *rot;
    *rot *= step;
    c
}

/// Board-rate sample index of system-rate bin `k` (symbol offset `sym_off`).
///
/// f32, not `libm::floor` on f64. `sym_off + k` is under 2^16, so the integer
/// part is exact; the fractional error is ~0.001 sample.
#[inline]
fn resample_jk(sym_off: usize, k: usize) -> (usize, f32) {
    let src = (sym_off + k) as f32 * (BOARD_RATE as f32 / SYSTEM_RATE as f32);
    let j = src as usize;
    (j, src - j as f32)
}

/// Board-rate GI via on-the-fly mix (does not write CAP except ring statics).
///
/// `cfo_hz` is removed with an f32 complex rotator. Two cursors (the GI and
/// the copy one FFT later) run in lockstep, so each candidate is a few
/// thousand multiplies instead of a `libm` sine per sample.
fn gi_search_board_live(
    mode: PreambleMode,
    words: &[u32],
    origin: usize,
    cfo_hz: f32,
    n: usize,
) -> Option<(usize, f32, f32)> {
    let fft = mode.fft;
    let gi = mode.gi;
    let scale = BOARD_RATE as f64 / SYSTEM_RATE as f64;
    let fft_b = ((fft as f64) * scale) as usize;
    let gi_b = ((gi as f64) * scale) as usize;
    if gi_b == 0 || gi_b > GI_MAX || n < fft_b + gi_b + 8 {
        return None;
    }
    let win_lo = 0usize;
    let win_hi = 4_600usize.min(n.saturating_sub(fft_b + gi_b + 1));
    if win_hi <= win_lo + 16 {
        return None;
    }

    // Fast ring path for common GIs; slow recompute for very long GIs.
    let use_ring = gi_b <= GI_RING;
    static mut RA: [u16; GI_RING] = [0; GI_RING];
    static mut RB: [u16; GI_RING] = [0; GI_RING];

    let w = -2.0 * PI * cfo_hz / BOARD_RATE as f32;
    let step = trig::cis_f32(w);
    let mut rot_a = trig::cis_f32(w * (origin + win_lo) as f32);
    let mut rot_b = trig::cis_f32(w * (origin + win_lo + fft_b) as f32);

    let mut p = Complex32::new(0.0, 0.0);
    let mut e = 0.0f32;
    for k in 0..gi_b {
        let a = mix_spin(words, origin + win_lo + k, &mut rot_a, step);
        let b = mix_spin(words, origin + win_lo + fft_b + k, &mut rot_b, step);
        if use_ring {
            unsafe {
                RA[k] = pack_i8(a);
                RB[k] = pack_i8(b);
            }
        }
        p += a * b.conj();
        e += a.re * a.re + a.im * a.im + b.re * b.re + b.im * b.im;
    }

    let mut best_s = win_lo;
    let mut best_abs = cnorm(p);
    let mut best_p = p;
    let mut best_e = e;
    let mut ri = 0usize;

    for s in win_lo..win_hi {
        let m = cnorm(p);
        if m > best_abs && (s >= 8 || m > best_abs * 1.1) {
            best_abs = m;
            best_s = s;
            best_p = p;
            best_e = e;
        }
        if s + 1 >= win_hi {
            break;
        }
        if use_ring {
            let (a_old, b_old) = unsafe { (unpack_i8(RA[ri]), unpack_i8(RB[ri])) };
            p -= a_old * b_old.conj();
            e -= a_old.re * a_old.re
                + a_old.im * a_old.im
                + b_old.re * b_old.re
                + b_old.im * b_old.im;
            let a_new = mix_spin(words, origin + s + gi_b, &mut rot_a, step);
            let b_new = mix_spin(words, origin + s + fft_b + gi_b, &mut rot_b, step);
            unsafe {
                RA[ri] = pack_i8(a_new);
                RB[ri] = pack_i8(b_new);
            }
            p += a_new * b_new.conj();
            e += a_new.re * a_new.re
                + a_new.im * a_new.im
                + b_new.re * b_new.re
                + b_new.im * b_new.im;
            ri += 1;
            if ri == gi_b {
                ri = 0;
            }
        } else {
            // Full recompute (rare long GI).
            p = Complex32::new(0.0, 0.0);
            e = 0.0;
            let sn = s + 1;
            let mut ra = trig::cis_f32(w * (origin + sn) as f32);
            let mut rb = trig::cis_f32(w * (origin + sn + fft_b) as f32);
            for k in 0..gi_b {
                let a = mix_spin(words, origin + sn + k, &mut ra, step);
                let b = mix_spin(words, origin + sn + fft_b + k, &mut rb, step);
                p += a * b.conj();
                e += a.re * a.re + a.im * a.im + b.re * b.re + b.im * b.im;
            }
        }
    }

    let gi_norm = best_abs / (0.5 * best_e).max(1e-12);
    if gi_norm < GI_HARD_MIN {
        defmt::info!("l1dec: GI hard-fail gi={=f32} s={=usize}", gi_norm, best_s);
        return None;
    }
    if gi_norm < GI_MIN {
        if best_s < 16 || best_s + 32 >= win_hi {
            defmt::info!("l1dec: GI weak-edge gi={=f32} s={=usize}", gi_norm, best_s);
            return None;
        }
        defmt::info!(
            "l1dec: GI soft-accept gi={=f32} s={=usize}",
            gi_norm,
            best_s
        );
    }
    if best_s < 8 && gi_norm < 0.35 {
        defmt::info!(
            "l1dec: edge GI rejected s={=usize} gi={=f32}",
            best_s,
            gi_norm
        );
        return None;
    }
    let resid = -carg(best_p) * BOARD_RATE as f32 / (2.0 * PI * fft_b as f32);
    Some((best_s, gi_norm, resid))
}

/// One FFT trial's input: resample the packed board-rate symbol to the
/// system rate, conjugate if asked, and remove the trial CFO, into
/// `words[0..2*fft]`. RAM-resident (see [`super::fft::fft_inplace`]).
#[cfg_attr(target_os = "none", link_section = ".data.ramfunc")]
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn resample_derotate(
    words: &mut [u32],
    pack_base: usize,
    off: usize,
    gi: usize,
    fft: usize,
    n_board_sym: usize,
    n_board_keep: usize,
    conj: bool,
    mut rot: Complex32,
    step_r: Complex32,
) {
    for k in 0..fft {
        let (j, f) = resample_jk(gi, k);
        let j0 = (off + j.min(n_board_sym.saturating_sub(1))).min(n_board_keep - 1);
        let j1 = (off + (j + 1).min(n_board_sym.saturating_sub(1))).min(n_board_keep - 1);
        let a = load_i8_pair(words, pack_base, j0);
        let b = load_i8_pair(words, pack_base, j1);
        let mut c = a * (1.0 - f) + b * f;
        if conj {
            c = Complex32::new(c.re, -c.im);
        }
        store_c(words, k, c * rot);
        rot = rot * step_r;
    }
}

#[inline(always)]
fn pilot_h(mode: PreambleMode, words: &[u32], active_i: usize) -> Complex32 {
    load_c(words, bin(mode, active_i)) / ref_value(mode, active_i)
}

#[cfg_attr(target_os = "none", link_section = ".data.ramfunc")]
#[inline(never)]
fn pilot_coherence_fd(mode: PreambleMode, words: &[u32]) -> f32 {
    let n_ref = mode.n_ref();
    let mut corr = Complex32::new(0.0, 0.0);
    let mut den = 0.0f32;
    let mut prev = Complex32::new(0.0, 0.0);
    let mut have = false;
    let mut i = 0usize;
    while i < n_ref {
        let pi = mode.ref_idx_u16(i) as usize;
        let h = pilot_h(mode, words, pi);
        if have {
            corr += Complex32::new(
                prev.re * h.re + prev.im * h.im,
                prev.im * h.re - prev.re * h.im,
            );
            den += cnorm(prev) * cnorm(h);
        }
        prev = h;
        have = true;
        i += 2;
    }
    if den < 1e-20 {
        0.0
    } else {
        cnorm(corr) / den
    }
}

/// Residual CFO (Hz @ system rate) from linear phase of pilot H vs active index.
///
/// After a near-correct TD wipe, remaining fractional error leaves a phase ramp
/// across pilots: `arg(H[k]) ≈ α + β k`. Map slope to frequency:
///   `f_res = β / (2π) · (Fs / N)`
///
/// Pure STO contributes only ~Fs·τ/N² Hz (≪ 1 Hz for modest τ), so a tens-of-Hz
/// estimate is dominated by residual CFO / ICI structure. Caller must accept
/// only when a re-FFT improves pilot coherence (sign/scale safety).
fn pilot_residual_cfo_hz(mode: PreambleMode, words: &[u32]) -> f32 {
    let n_ref = mode.n_ref();
    if n_ref < 8 {
        return 0.0;
    }
    // Subsample dense pilot sets (dx=3 can be thousands).
    let step = if n_ref > 512 {
        8usize
    } else if n_ref > 128 {
        4
    } else if n_ref > 32 {
        2
    } else {
        1
    };

    let mut prev_phase = 0.0f32;
    let mut have = false;
    let mut n = 0.0f32;
    let mut sum_k = 0.0f32;
    let mut sum_p = 0.0f32;
    let mut sum_kk = 0.0f32;
    let mut sum_kp = 0.0f32;

    let mut i = 0usize;
    while i < n_ref {
        let k = mode.ref_idx_u16(i) as usize;
        let h = pilot_h(mode, words, k);
        // Skip near-zero pilots (noise-dominated phase).
        if h.re * h.re + h.im * h.im < 1e-12 {
            i += step;
            continue;
        }
        let mut ph = carg(h);
        if have {
            let mut d = ph - prev_phase;
            // Unwrap into (-π, π] relative to previous sample.
            if d > PI {
                d -= 2.0 * PI;
            } else if d < -PI {
                d += 2.0 * PI;
            }
            ph = prev_phase + d;
        }
        prev_phase = ph;
        have = true;

        let kf = k as f32;
        n += 1.0;
        sum_k += kf;
        sum_p += ph;
        sum_kk += kf * kf;
        sum_kp += kf * ph;
        i += step;
    }

    if n < 8.0 {
        return 0.0;
    }
    let denom = n * sum_kk - sum_k * sum_k;
    if libm::fabsf(denom) < 1.0 {
        return 0.0;
    }
    // β: rad per active-subcarrier index step (≈ one FFT bin).
    let beta = (n * sum_kp - sum_k * sum_p) / denom;
    let scs = SYSTEM_RATE as f32 / mode.fft as f32;
    beta / (2.0 * PI) * scs
}

#[cfg_attr(target_os = "none", link_section = ".data.ramfunc")]
#[inline(never)]
fn fft_and_coherence(mode: PreambleMode, words: &mut [u32]) -> f32 {
    let fft = mode.fft;
    {
        let buf =
            unsafe { core::slice::from_raw_parts_mut(words.as_mut_ptr() as *mut Complex32, fft) };
        fft_inplace(buf);
        let inv_sqrt = 1.0 / super::trig::sqrtf(fft as f32);
        for s in buf.iter_mut() {
            *s *= inv_sqrt;
        }
    }
    pilot_coherence_fd(mode, words)
}

// ---------------------------------------------------------------------------
// Frequency interleaver H (A/322 / gr-atsc3 freqinterleaver)
// ---------------------------------------------------------------------------
//
// Preamble symbol 0 uses the "even" bitperm + initial LFSR2 (matches flash
// `h_u16`). Symbol 1 uses the "odd" bitperm with the same LFSR2. Later even
// symbols advance LFSR2. 32K stores the inverse of the odd list into the even
// table (gr-atsc3 quirk); we mirror that when `fft == 32768`.

const BITPERM_8K_EVEN: [u8; 12] = [7, 1, 4, 2, 9, 6, 8, 10, 0, 3, 11, 5];
const BITPERM_8K_ODD: [u8; 12] = [11, 4, 9, 3, 1, 2, 5, 0, 6, 7, 10, 8];
const BITPERM_16K_EVEN: [u8; 13] = [9, 7, 6, 10, 12, 5, 1, 11, 0, 2, 3, 4, 8];
const BITPERM_16K_ODD: [u8; 13] = [6, 8, 10, 12, 2, 0, 4, 1, 11, 3, 5, 9, 7];
const BITPERM_32K: [u8; 14] = [7, 13, 3, 4, 9, 2, 12, 11, 1, 8, 10, 0, 5, 6];

const LOGIC_8K: &[u8] = &[0, 1, 4, 6];
const LOGIC_16K: &[u8] = &[0, 1, 4, 5, 9, 11];
const LOGIC_32K: &[u8] = &[0, 1, 2, 12];
const LOGIC2_8K: &[u8] = &[0, 1, 4, 5, 9, 11];
const LOGIC2_16K: &[u8] = &[0, 1, 2, 12];
const LOGIC2_32K: &[u8] = &[0, 1];

/// Build frequency-interleaver address table H[0..ncells) for preamble symbol
/// `sym_idx` (0 = first). Writes into `out` (must be ≥ ncells). Returns ncells
/// or 0 on unsupported FFT / short buffer.
fn build_freq_h(fft: usize, ncells: usize, sym_idx: usize, out: &mut [u16]) -> usize {
    if out.len() < ncells || ncells == 0 {
        return 0;
    }
    let (pn_degree, pn_mask, logic, logic2, bitperm_even, bitperm_odd) = match fft {
        8192 => (
            12i32,
            0xfff_i32,
            LOGIC_8K,
            LOGIC2_8K,
            &BITPERM_8K_EVEN[..],
            &BITPERM_8K_ODD[..],
        ),
        16384 => (
            13i32,
            0x1fff_i32,
            LOGIC_16K,
            LOGIC2_16K,
            &BITPERM_16K_EVEN[..],
            &BITPERM_16K_ODD[..],
        ),
        // 32K multi-sym uses the same bitperm even/odd; L1 almost always fits
        // in one 32K symbol so multi-sym H is rarely needed. Use even table.
        32768 => (
            14i32,
            0x3fff_i32,
            LOGIC_32K,
            LOGIC2_32K,
            &BITPERM_32K[..],
            &BITPERM_32K[..],
        ),
        _ => return 0,
    };

    // LFSR2 for this symbol: start at init, advance on each even i>0 up to sym_idx.
    let mut lfsr2: i32 = (pn_mask << 1) | 0x1;
    let mut i = 0usize;
    while i <= sym_idx {
        if i > 0 && (i % 2) == 0 {
            let mut result = 0i32;
            for &k in logic2 {
                result ^= (lfsr2 >> k) & 1;
            }
            lfsr2 &= (pn_mask << 1) | 0x1;
            lfsr2 >>= 1;
            lfsr2 |= result << pn_degree;
        }
        i += 1;
    }

    let odd = (sym_idx % 2) == 1;
    let bitperm = if odd { bitperm_odd } else { bitperm_even };
    let max_states = fft as i32;
    let mut lfsr = 0i32;
    let mut q = 0usize;

    // For 32K invert path we first fill a temp of "odd" addresses then invert.
    // Use `out` as forward storage then invert in place if needed.
    for j in 0..max_states {
        if j == 0 || j == 1 {
            lfsr = 0;
        } else if j == 2 {
            lfsr = 1;
        } else {
            let mut result = 0i32;
            for &l in logic {
                result ^= (lfsr >> l) & 1;
            }
            lfsr &= pn_mask;
            lfsr >>= 1;
            lfsr |= result << (pn_degree - 1);
        }
        let mut addr = 0i32;
        for n in 0..pn_degree as usize {
            addr |= ((lfsr >> n) & 0x1) << (bitperm[n] as i32);
        }
        addr += (j % 2) * (max_states / 2);
        addr ^= lfsr2;
        if (addr as usize) < ncells && q < ncells {
            out[q] = addr as u16;
            q += 1;
        }
    }
    if q != ncells {
        defmt::warn!(
            "l1dec: H build fft={=usize} sym={=usize} q={=usize} want={=usize}",
            fft,
            sym_idx,
            q,
            ncells
        );
    }
    q.min(ncells)
}

/// Read H[n] packed as little-endian u16 pairs in `words[base_u32..]`.
#[inline]
fn h_from_words(words: &[u32], base_u32: usize, n: usize) -> u16 {
    let b = base_u32 * 4 + n * 2;
    let bytes =
        unsafe { core::slice::from_raw_parts(words.as_ptr() as *const u8, words.len() * 4) };
    u16::from_le_bytes([bytes[b], bytes[b + 1]])
}

/// Symbol-0 DFT channel estimate (length of the fine frequency grid).
struct DftEq {
    len: usize,
    mean_h2: f32,
    n0: f32,
}

/// Inverse FFT matching [`fft_inplace`] (conjugate, forward, conjugate) with 1/N.
fn ifft_scale(buf: &mut [Complex32]) {
    let inv = 1.0 / buf.len() as f32;
    for c in buf.iter_mut() {
        *c = c.conj();
    }
    fft_inplace(buf);
    for c in buf.iter_mut() {
        *c = c.conj() * inv;
    }
}

/// First `n_c` complexes of `words`, packed as `re, im` f32 bit patterns.
fn mut_c32(words: &mut [u32], n_c: usize) -> Option<&mut [Complex32]> {
    let u32s = n_c.checked_mul(2)?;
    if words.len() < u32s {
        return None;
    }
    let ptr = words.as_mut_ptr() as *mut Complex32;
    Some(unsafe { core::slice::from_raw_parts_mut(ptr, n_c) })
}

fn gcd(mut a: usize, mut b: usize) -> usize {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a
}

/// Shortest signed angle in `(−π, π]`. A difference of two `atan2` results
/// lies in `(−2π, 2π)`, so one fold is enough.
fn wrap_pi(d: f32) -> f32 {
    if d > PI {
        d - 2.0 * PI
    } else if d < -PI {
        d + 2.0 * PI
    } else {
        d
    }
}

/// Magnitude/phase lerp. A single echo inside the guard is a straight line in
/// phase; the complex chord cuts across that arc (about 90° between dx=12
/// pilots at a 100 µs echo). A deep fade makes the weak pilot's phase noise,
/// so those gaps stay on the chord.
fn polar_lerp(ha: Complex32, hb: Complex32, t: f32) -> Complex32 {
    let ma = cnorm(ha);
    let mb = cnorm(hb);
    if ma * 4.0 < mb || mb * 4.0 < ma {
        return ha * (1.0 - t) + hb * t;
    }
    let mag = ma * (1.0 - t) + mb * t;
    let ang = carg(ha) + t * wrap_pi(carg(hb) - carg(ha));
    trig::cis_f32(ang) * mag
}

fn lerp_gap(buf: &mut [Complex32], len: usize, from: usize, to: usize, ha: Complex32, hb: Complex32) {
    let gap = (to + len - from) % len;
    if gap < 2 {
        return;
    }
    for s in 1..gap {
        let t = s as f32 / gap as f32;
        buf[(from + s) % len] = ha * (1.0 - t) + hb * t;
    }
}

/// Largest power-of-two grid on which every `dx` pilot lands on a bin and
/// which still leaves room for the raw-pilot snapshot.
fn span_grid_len(fft: usize, dx: usize, free_c: usize, n_pilots: usize) -> Option<usize> {
    let g = gcd(fft, dx);
    if g == 0 {
        return None;
    }
    // `dx * L` is a multiple of `fft` exactly when `L` is a multiple of
    // `fft/gcd`. That minimum is itself a power of two for these FFTs.
    let min_l = fft / g;
    if !min_l.is_power_of_two() || min_l < 64 {
        return None;
    }
    let mut l = min_l;
    while l.saturating_mul(2) <= fft && l.saturating_mul(2).saturating_add(n_pilots) <= free_c {
        l = l.saturating_mul(2);
    }
    if l.saturating_add(n_pilots) > free_c || l > fft {
        return None;
    }
    Some(l)
}

/// Grid bin of FFT bin `k`. `None` when `k` is not on the grid.
fn grid_idx(k: usize, l: usize, fft: usize) -> Option<usize> {
    let num = (k as u64).checked_mul(l as u64)?;
    if fft == 0 || num % fft as u64 != 0 {
        return None;
    }
    Some(((num / fft as u64) % l as u64) as usize)
}

/// GI-windowed DFT when `dx` does not divide `fft` (ps=112 is dx=12, ps=102
/// is dx=24; both leave a remainder of 8 on a 32K FFT).
///
/// Pilots land on an `L`-point grid, `L` a power of two, every `dx·L/fft`
/// bins. A delay of `d` samples is tap `d` of the length-`L` IFFT (the grid
/// bins are every `fft/L` carrier, so the tone is `exp(−2πj·i·d/L)`). The
/// aperture before aliasing is `L` samples, which covers GI 1024 at `L=8192`.
///
/// Holes between adjacent pilots are filled on a constant phase slope before
/// the first IFFT. Leaving them zero is a sinc interpolator, and a complex
/// chord misses the echo this path exists for. The unused carriers past the
/// active band stay a chord: extending one slope across that gap winds with
/// the delay and is not observed. Two window passes then replace both fills
/// with the time-limited continuation. `dx` 3 and 6 on a 32K FFT have no
/// grid that fits the capture tail and stay on linear interpolation.
fn try_dft_span_eq(mode: PreambleMode, words: &mut [u32]) -> Option<DftEq> {
    let fft = mode.fft;
    let dx = mode.preamble_dx();
    let active = mode.active();
    let gi = mode.gi;
    if dx == 0 || fft == 0 || active == 0 || gi == 0 || 2 * fft >= words.len() {
        return None;
    }
    let n_pilots = (active - 1) / dx + 1;
    if n_pilots < 8 {
        return None;
    }
    let free_c = (words.len() - 2 * fft) / 2;
    let l = span_grid_len(fft, dx, free_c, n_pilots)?;
    let dx_l = (dx as u64).checked_mul(l as u64)?;
    if dx_l % fft as u64 != 0 {
        return None;
    }
    let step = (dx_l / fft as u64) as usize;
    if step == 0 || step >= l {
        return None;
    }
    // A delay of `gi` samples rotates `2π·dx·gi/fft` between pilots. The
    // short arc is that slope only while the rotation stays under half a turn.
    let polar_ok = (dx as u64).saturating_mul(gi as u64).saturating_mul(2) < fft as u64;

    let mut pre = 32usize.min(gi);
    if gi + pre > l / 2 {
        pre = (l / 2).saturating_sub(gi);
    }
    if pre < 4 || gi >= l {
        return None;
    }

    let (body, tail_words) = words.split_at_mut(2 * fft);
    let buf = mut_c32(tail_words, l + n_pilots)?;
    for c in buf.iter_mut() {
        *c = Complex32::new(0.0, 0.0);
    }

    let mut p = 0usize;
    let mut ai = 0usize;
    let mut prev_idx: Option<usize> = None;
    let mut prev_h = Complex32::new(0.0, 0.0);
    let mut first_idx = 0usize;
    let mut first_h = Complex32::new(0.0, 0.0);
    while ai < active {
        let idx = grid_idx(bin(mode, ai), l, fft)?;
        let h = pilot_h(mode, body, ai);
        if let Some(from) = prev_idx {
            if (from + step) % l != idx {
                return None;
            }
            for s in 1..step {
                let t = s as f32 / step as f32;
                let hole = if polar_ok {
                    polar_lerp(prev_h, h, t)
                } else {
                    prev_h * (1.0 - t) + h * t
                };
                buf[(from + s) % l] = hole;
            }
        } else {
            first_idx = idx;
            first_h = h;
        }
        buf[idx] = h;
        buf[l + p] = h;
        prev_idx = Some(idx);
        prev_h = h;
        p += 1;
        ai += dx;
    }
    if p != n_pilots {
        return None;
    }
    // Chord across the unused carriers. The second pass replaces it.
    lerp_gap(buf, l, prev_idx?, first_idx, prev_h, first_h);

    const PASSES: usize = 2;
    let mut n0 = 0.0f32;
    for pass in 0..PASSES {
        ifft_scale(&mut buf[..l]);
        let last = pass + 1 == PASSES;
        let mut disc_p = 0.0f32;
        let mut n_disc = 0usize;
        for n in 0..l {
            let keep = n < gi || n >= l - pre;
            if keep {
                continue;
            }
            if last {
                let c = buf[n];
                disc_p += c.re * c.re + c.im * c.im;
                n_disc += 1;
            }
            buf[n] = Complex32::new(0.0, 0.0);
        }
        if last {
            let tap = if n_disc > 0 {
                disc_p / n_disc as f32
            } else {
                0.0
            };
            // Per-tap power is σ²_H / L. Guard bins were synthesized, so
            // scale by L / n_pilots or n0 comes out low by that fraction.
            let sigma_h = (l as f32) * tap * (l as f32 / n_pilots as f32);
            let amp = mode.pilot_amp();
            n0 = amp * amp * sigma_h;
        }
        fft_inplace(&mut buf[..l]);
        if !last {
            let mut rp = 0usize;
            let mut rai = 0usize;
            while rai < active {
                let idx = grid_idx(bin(mode, rai), l, fft)?;
                let h = buf[l + rp];
                buf[idx] = h;
                rp += 1;
                rai += dx;
            }
        }
    }

    let mut mean_h2 = 0.0f32;
    ai = 0;
    while ai < active {
        let idx = grid_idx(bin(mode, ai), l, fft)?;
        let h = buf[idx];
        mean_h2 += h.re * h.re + h.im * h.im;
        ai += dx;
    }
    mean_h2 /= n_pilots as f32;
    if !(mean_h2.is_finite() && n0.is_finite()) {
        return None;
    }
    // `M` is the pilot spacing on this grid (3 for dx=12, 6 for dx=24),
    // not `fft/dx`. The comb path logs the comb length in the same field.
    defmt::info!(
        "l1dec: dft-eq M={=usize} L={=usize} gi={=usize} pre={=usize} pilots={=usize}",
        step,
        l,
        gi,
        pre,
        n_pilots
    );
    Some(DftEq {
        len: l,
        mean_h2,
        n0,
    })
}

/// GI-windowed DFT estimate on the uniform preamble-pilot comb.
///
/// Pilots sit every `dx` bins. A length-`fft/dx` IFFT is the impulse response
/// at one-sample resolution (any echo inside the guard, which linear
/// interpolation across a 90° pilot spacing cannot follow). Taps outside
/// `[−pre, GI)` are dropped, the kept taps are FFT'd on the finest power-of-two
/// grid that fits after the symbol FFT, and data bins lerp that grid.
///
/// One extra IFFT/FFT pins the measured pilots and windows again, so the guard
/// band is the time-limited continuation rather than a straight line across
/// Nyquist. `n0` is the discarded-tap power, scaled back to an FFT-bin residual
/// `|rx − H·known|²`. A spacing that does not divide the FFT (dx 12 and 24)
/// goes to [`try_dft_span_eq`]. Returns `None` when neither grid fits in the
/// tail of `words` (the caller keeps linear interpolation). The packed
/// board-rate IQ at the end of `words` is no longer read after the last
/// pilot score, so this may overwrite it.
fn try_dft_preamble_eq(mode: PreambleMode, words: &mut [u32]) -> Option<DftEq> {
    let fft = mode.fft;
    let dx = mode.preamble_dx();
    let active = mode.active();
    let gi = mode.gi;
    if dx == 0 || active == 0 || gi == 0 || fft == 0 {
        return None;
    }
    // Comb length M = fft/dx is an integer power of two for dx 8/16/32.
    // dx 12 and 24 leave a remainder (8 on a 32K FFT) and take the span grid.
    let comb = fft % dx == 0 && {
        let m = fft / dx;
        m.is_power_of_two() && m >= 64 && gi <= m / 2
    };
    if !comb {
        return try_dft_span_eq(mode, words);
    }
    let m = fft / dx;
    let mut pre = 32usize.min(gi);
    if gi + pre > m / 2 {
        pre = (m / 2).saturating_sub(gi);
    }
    if pre < 4 {
        return None;
    }
    // Raw pilot snapshot occupies comb indices [m, 2m) until the fine FFT.
    let free_c = words.len().saturating_sub(2 * fft) / 2;
    if free_c < 2 * m {
        return None;
    }
    let mut l = m;
    while l * 2 <= free_c && l * 2 <= fft {
        l *= 2;
    }
    // Snapshot of the raw pilots sits at comb indices [m, 2m).
    if l < 2 * m || 2 * fft >= words.len() {
        return None;
    }
    // Body and tail are disjoint: pilot loads must not borrow `words` while
    // the tail is the complex scratch.
    let (body, tail_words) = words.split_at_mut(2 * fft);
    let buf = mut_c32(tail_words, l)?;
    for c in buf.iter_mut() {
        *c = Complex32::new(0.0, 0.0);
    }

    let mut n_pilots = 0usize;
    let mut c_first = 0usize;
    let mut c_last = 0usize;
    let mut ai = 0usize;
    while ai < active {
        let k = bin(mode, ai);
        if k % dx != 0 {
            return None;
        }
        let c = k / dx;
        if c >= m {
            return None;
        }
        let h = pilot_h(mode, body, ai);
        buf[c] = h;
        if n_pilots == 0 {
            c_first = c;
        }
        c_last = c;
        n_pilots += 1;
        ai += dx;
    }
    if n_pilots < 8 {
        return None;
    }
    for c in 0..m {
        buf[m + c] = buf[c];
    }
    // Straight-line fill across the unmeasured Nyquist gap. The second pass
    // replaces this with the time-limited continuation.
    let gap = (c_first + m - c_last) % m;
    if gap >= 2 {
        let ha = buf[c_last];
        let hb = buf[c_first];
        for s in 1..gap {
            let t = s as f32 / gap as f32;
            buf[(c_last + s) % m] = ha * (1.0 - t) + hb * t;
        }
    }

    const PASSES: usize = 2;
    let mut n0 = 0.0f32;
    for pass in 0..PASSES {
        ifft_scale(&mut buf[..m]);
        let last = pass + 1 == PASSES;
        let mut disc_p = 0.0f32;
        let mut n_disc = 0usize;
        for n in 0..m {
            let keep = n < gi || n >= m - pre;
            if keep {
                continue;
            }
            if last {
                let c = buf[n];
                disc_p += c.re * c.re + c.im * c.im;
                n_disc += 1;
            }
            buf[n] = Complex32::new(0.0, 0.0);
        }
        if last {
            let tap = if n_disc > 0 {
                disc_p / n_disc as f32
            } else {
                0.0
            };
            // Per-tap power is σ²_H / M. The guard bins were synthesized, so
            // scale by M / n_pilots or n0 comes out low by that fraction.
            let sigma_h = (m as f32) * tap * (m as f32 / n_pilots as f32);
            let amp = mode.pilot_amp();
            n0 = amp * amp * sigma_h;
        } else {
            fft_inplace(&mut buf[..m]);
            let mut rai = 0usize;
            while rai < active {
                let c = bin(mode, rai) / dx;
                buf[c] = buf[m + c];
                rai += dx;
            }
        }
    }

    // Length-L FFT of the kept taps. Causal delays stay at the front;
    // pre-echoes (indices ≥ M/2) move to the end of L. `gi + pre ≤ M/2`,
    // so a kept causal tap is never moved.
    if l > m {
        for n in (m / 2..m).rev() {
            buf[n + (l - m)] = buf[n];
            buf[n] = Complex32::new(0.0, 0.0);
        }
        for n in m..(l - m / 2) {
            buf[n] = Complex32::new(0.0, 0.0);
        }
    }
    fft_inplace(&mut buf[..l]);

    let rep = l / m;
    let mut mean_h2 = 0.0f32;
    ai = 0;
    while ai < active {
        let c = bin(mode, ai) / dx;
        let h = buf[c * rep];
        mean_h2 += h.re * h.re + h.im * h.im;
        ai += dx;
    }
    mean_h2 /= n_pilots as f32;
    if !(mean_h2.is_finite() && n0.is_finite()) {
        return None;
    }
    defmt::info!(
        "l1dec: dft-eq M={=usize} L={=usize} gi={=usize} pre={=usize} pilots={=usize}",
        m,
        l,
        gi,
        pre,
        n_pilots
    );
    Some(DftEq {
        len: l,
        mean_h2,
        n0,
    })
}

/// `H` at FFT bin `bin_k` from the length-`l` grid stored at `words[2*fft..]`.
fn h_from_dft_grid(words: &[u32], fft: usize, l: usize, bin_k: usize) -> Complex32 {
    let step = fft / l;
    let p0 = bin_k / step;
    let rem = bin_k - p0 * step;
    let at = |p: usize| -> Complex32 {
        let i = 2 * fft + 2 * p;
        Complex32::new(f32::from_bits(words[i]), f32::from_bits(words[i + 1]))
    };
    if rem == 0 || step == 0 {
        return at(p0 % l);
    }
    let t = rem as f32 / step as f32;
    let p1 = if p0 + 1 == l { 0 } else { p0 + 1 };
    at(p0) * (1.0 - t) + at(p1) * t
}

/// Mean |H|² and leave-one-out residual power on preamble pilots.
/// Neighbors are `step` pilots away so the same subsample as `mean_h2` is used.
fn pilot_eq_stats(mode: PreambleMode, words: &[u32]) -> (f32, f32) {
    let n_ref = mode.n_ref();
    let step = if n_ref > 512 { 2 } else { 1 };
    let mut mean_h2 = 0.0f32;
    let mut n_mean = 0usize;
    let mut n0 = 0.0f32;
    let mut n_n0 = 0usize;
    let mut i = 0usize;
    while i < n_ref {
        let di = mode.ref_idx_u16(i) as usize;
        let h = pilot_h(mode, words, di);
        mean_h2 += h.re * h.re + h.im * h.im;
        n_mean += 1;
        if i >= step && i + step < n_ref {
            let a = mode.ref_idx_u16(i - step) as usize;
            let b = mode.ref_idx_u16(i + step) as usize;
            let ha = pilot_h(mode, words, a);
            let hb = pilot_h(mode, words, b);
            let h_interp = if b == a {
                ha
            } else {
                let t = (di - a) as f32 / (b - a) as f32;
                ha * (1.0 - t) + hb * t
            };
            let rx = load_c(words, bin(mode, di));
            let e = rx - h_interp * ref_value(mode, di);
            n0 += e.re * e.re + e.im * e.im;
            n_n0 += 1;
        }
        i += step;
    }
    mean_h2 /= n_mean.max(1) as f32;
    n0 /= n_n0.max(1) as f32;
    (mean_h2, n0)
}

/// Equalize from already-FFTed body in words[0..FFT]. Channel estimate from
/// pilots. Symbol 0 uses a GI-windowed DFT: the `dx` comb when `fft/dx` is a
/// power of two, otherwise a scaled grid ([`try_dft_span_eq`]). If that grid
/// does not fit, or a caller-supplied interleaver table is packed in the tail,
/// H is the linear interpolate of raw pilots. `h_base_u32`: if `Some(off)`, H[] is packed as
/// u16 LE at `words[off..]` (built by [`build_freq_h`]); else use flash
/// symbol-0 H. Returns `(n_cells, mean_h2, n0)`.
fn equalize_ffted_h(
    mode: PreambleMode,
    words: &mut [u32],
    cells: &mut [Complex32],
    h_base_u32: Option<usize>,
    need_cells: Option<usize>,
) -> (usize, f32, f32) {
    let data_cells = mode.data_cells();
    let n_ref = mode.n_ref();
    // Cells past what L1 will read are never looked at: skip their channel
    // lookup and multiply.
    let n_keep = cells.len().min(data_cells).min(need_cells.unwrap_or(usize::MAX));
    let t_dft = super::time_us();

    // The DFT grid occupies the tail of `words`. Skip it when an interleaver
    // table is already packed there.
    let dft = if h_base_u32.is_none() {
        try_dft_preamble_eq(mode, words)
    } else {
        None
    };
    let (mean_h2, n0) = match dft {
        Some(ref d) => (d.mean_h2, d.n0),
        None => pilot_eq_stats(mode, words),
    };
    let dft_len = dft.map(|d| d.len).unwrap_or(0);
    let norm = if mean_h2 > 1e-20 { 1.0 / mean_h2 } else { 1.0 };
    unsafe { EQ_DFT_US = super::time_us().wrapping_sub(t_dft) };

    for c in cells.iter_mut().take(n_keep) {
        *c = Complex32::new(0.0, 0.0);
    }

    let mut r = 0usize;
    for n in 0..data_cells {
        let dest = match h_base_u32 {
            Some(off) => h_from_words(words, off, n) as usize,
            None => mode.h_u16(n) as usize,
        };
        if dest >= n_keep {
            continue;
        }
        let di = mode.data_idx_u16(n) as usize;
        let h = if dft_len > 0 {
            h_from_dft_grid(words, mode.fft, dft_len, bin(mode, di))
        } else if di <= mode.ref_idx_u16(0) as usize {
            pilot_h(mode, words, mode.ref_idx_u16(0) as usize)
        } else if di >= mode.ref_idx_u16(n_ref - 1) as usize {
            pilot_h(mode, words, mode.ref_idx_u16(n_ref - 1) as usize)
        } else {
            while r + 1 < n_ref && mode.ref_idx_u16(r + 1) as usize <= di {
                r += 1;
            }
            let a = mode.ref_idx_u16(r) as usize;
            let b = mode.ref_idx_u16(r + 1) as usize;
            let ha = pilot_h(mode, words, a);
            let hb = pilot_h(mode, words, b);
            if b == a {
                ha
            } else {
                let t = (di - a) as f32 / (b - a) as f32;
                ha * (1.0 - t) + hb * t
            }
        };
        cells[dest] = load_c(words, bin(mode, di)) * h.conj() * norm;
    }
    (n_keep, mean_h2, n0)
}

/// Equalize with flash H (preamble symbol 0).
fn equalize_ffted(
    mode: PreambleMode,
    words: &mut [u32],
    cells: &mut [Complex32],
    need_cells: Option<usize>,
) -> (usize, f32, f32) {
    equalize_ffted_h(mode, words, cells, None, need_cells)
}

/// Metadata for subsequent preamble symbol(s) packed as i8 IQ into free CELLS.
/// CAP is reused as the LDPC arena after OFDM, so multi-sym IQ must live in CELLS.
#[derive(Clone, Copy)]
pub struct SubPackMeta {
    /// First free cell index after symbol-0 equalized cells (pack lives here).
    pub pack_cell0: usize,
    pub n_board_keep: usize,
    /// Sample index of GI start within the pack (usually `margin_b`).
    pub sym_rel: usize,
    pub best_dt: isize,
    pub best_conj: bool,
    /// How many subsequent OFDM symbols were packed (1 = symbol 1 only).
    pub n_packed: u8,
    pub n_board_sym: usize,
}

/// Result of preamble OFDM (symbol 0 + optional subsequent packs).
#[derive(Clone, Copy)]
pub struct OfdmCapture {
    /// Equalized cells written (symbol 0 only until [`append_subsequent`]).
    pub n_cells: usize,
    pub gi_norm: f32,
    pub cfo: f32,
    pub sub: Option<SubPackMeta>,
    /// Mean |H|² over preamble pilots (symbol 0, blended if subsequent EQ ran).
    pub mean_h2: f32,
    /// Pilot leave-one-out residual power mean(|rx − H_interp·known|²).
    pub n0: f32,
    /// Best preamble-pilot coherence from the CFO/timing search (0..1).
    pub pilot_score: f32,
    /// Full resample+FFT trials spent on symbol 0.
    pub n_fft: u8,
    /// The locked one-trial path was taken (no CFO/timing search).
    pub fast: bool,
    /// Guard-interval CFO for this capture (Hz): the candidate the GI search
    /// used plus the residual from the GI correlation phase. A fresh
    /// estimate every decode, ambiguous by one carrier spacing.
    pub gi_cfo: f32,
    /// Stage times (ms): guard-interval search, all FFT trials, equalize + pack.
    pub gi_ms: u16,
    pub fft_ms: u16,
    pub eq_ms: u16,
    /// Part of `eq_ms` spent on the channel estimate.
    pub dft_ms: u16,
    /// Keeping symbol 1 for a multi-symbol preamble.
    pub pack_ms: u16,
}

/// What the caller already knows from a cached L1-Basic. Both fields only
/// trim work; a wrong hint shows up as an L1-Detail CRC failure, which drops
/// the cache.
#[derive(Clone, Copy, Default)]
pub struct OfdmHint {
    /// Equalized cells L1-Basic + L1-Detail will read. `None` = all that fit.
    pub need_cells: Option<usize>,
    /// The preamble is one OFDM symbol: do not keep symbol 1.
    pub single_preamble: bool,
}

/// Microseconds the last symbol-0 equalize spent on the channel estimate.
static mut EQ_DFT_US: u32 = 0;

/// Locked one-trial path bookkeeping (see `capture_to_cells`). Core 1 only.
struct FastState {
    /// Pilot coherence of the last searched decode. 0 = none yet.
    baseline: f32,
    /// One-trial decodes since that search.
    run: u8,
}
static mut FAST_STATE: FastState = FastState {
    baseline: 0.0,
    run: 0,
};
/// The warm-prior trial must reach this fraction of the searched baseline.
const FAST_KEEP: f32 = 0.9;
/// Search again after this many one-trial decodes.
const FAST_RESEARCH_EVERY: u8 = 16;

/// Active carriers for FFT + Cred (A/322). First preamble always Cred=4.
fn carriers_for_cred(fft: usize, max_carriers: usize, cred: u8) -> usize {
    let t: &[usize] = match fft {
        8192 => &[6913, 6817, 6721, 6625, 6529],
        16384 => &[13825, 13633, 13441, 13249, 13057],
        32768 => &[27649, 27265, 26881, 26497, 26113],
        _ => return max_carriers,
    };
    t.get(cred as usize).copied().unwrap_or(t[4])
}

/// 8K continual pilots on the max-carrier grid (gr-atsc3). Enough for CH31.
const CP_TABLE_8K: [u16; 48] = [
    59, 167, 307, 469, 637, 751, 865, 1031, 1159, 1333, 1447, 1607, 1811, 1943, 2041, 2197, 2323,
    2519, 2605, 2767, 2963, 3029, 3175, 3325, 3467, 3665, 3833, 3901, 4073, 4235, 4325, 4511, 4627,
    4825, 4907, 5051, 5227, 5389, 5531, 5627, 5833, 5905, 6053, 6197, 6353, 6563, 6637, 6809,
];

fn cp_table(max_carriers: usize) -> &'static [u16] {
    match max_carriers {
        6913 => &CP_TABLE_8K,
        // 16K/32K: fall back to empty → only preamble pilots (still decodes if SNR high)
        _ => &[],
    }
}

/// Fill `out[0..active)` with pilot PRBS bits (A/322 seed 0x1b).
fn fill_pilot_prbs(out: &mut [u8]) {
    let mut sr: i32 = 0x1b;
    for o in out.iter_mut() {
        *o = (sr & 1) as u8;
        let b = (sr ^ (sr >> 1) ^ (sr >> 3) ^ (sr >> 4)) & 1;
        sr >>= 1;
        if b != 0 {
            sr |= 0x1000;
        }
    }
}

#[inline]
fn bin_active(fft: usize, active: usize, i: usize) -> usize {
    let off = i as isize - (active / 2) as isize;
    ((off + fft as isize).rem_euclid(fft as isize)) as usize
}

/// Store one i8 IQ sample into CELLS free region as packed u16 pairs.
/// Layout: 4 samples per Complex32 cell (8 bytes).
fn store_pack_i8(cells: &mut [Complex32], pack_cell0: usize, idx: usize, c: Complex32) {
    let p = pack_i8(c);
    let byte_off = idx * 2;
    let cell = pack_cell0 + byte_off / 8;
    let within = (byte_off % 8) / 2; // 0..3 u16 slots
    if cell >= cells.len() {
        return;
    }
    let base = unsafe { &mut *(cells.as_mut_ptr().add(cell) as *mut [u16; 4]) };
    base[within] = p;
}

fn load_pack_i8(cells: &[Complex32], pack_cell0: usize, idx: usize) -> Complex32 {
    let byte_off = idx * 2;
    let cell = pack_cell0 + byte_off / 8;
    let within = (byte_off % 8) / 2;
    if cell >= cells.len() {
        return Complex32::new(0.0, 0.0);
    }
    let base = unsafe { &*(cells.as_ptr().add(cell) as *const [u16; 4]) };
    unpack_i8(base[within])
}

/// After L1B: equalize subsequent preamble symbols from IQ packed in CELLS,
/// using Cred/PAPR from L1-Basic. Writes into `cells[sym0_cells..]`.
/// `words` is reused as FFT + H scratch (LDPC arena is rebuilt later).
pub fn append_subsequent(
    mode: PreambleMode,
    words: &mut [u32],
    cells: &mut [Complex32],
    cap: &mut OfdmCapture,
    cred: u8,
    papr_tr: bool,
    n_preamble: usize,
    need_cells: usize,
) -> usize {
    let Some(sub) = cap.sub else {
        return cap.n_cells;
    };
    let fft = mode.fft;
    let gi = mode.gi;
    let max_c = mode.geom().max_carriers as usize;
    let dx = mode.preamble_dx();
    let mut n_cells = cap.n_cells;
    let pack_cell0 = sub.pack_cell0;

    let active = carriers_for_cred(fft, max_c, cred);
    let shift = (max_c - active) / 2;
    let cps = cp_table(max_c);

    // CP lookup: do **not** put an 8 KiB bool table on Core1's 6 KiB stack
    // (that hard-faulted after LOCK → L1 submit). 48-entry linear scan is fine.
    let is_cp_at = |i: usize| -> bool {
        let abs = i + shift;
        cps.iter().any(|&v| v as usize == abs)
    };

    // Count data cells for this geometry (papr_tr TR not yet applied).
    let mut n_data = 0usize;
    for i in 0..active {
        if i % dx != 0 && !is_cp_at(i) {
            n_data += 1;
        }
    }
    if n_data == 0 {
        return n_cells;
    }
    let _ = papr_tr;

    // CAP layout during subsequent EQ:
    //   [0, 2*fft)           FFT Complex32 body
    //   [2*fft, …)           H u16[n_data]
    //   then                 ref_idx u16[n_ref]
    //   then                 prbs u8[active]
    let h_u32_off = 2 * fft;
    let h_u32_need = (n_data + 1) / 2;
    // Worst-case n_ref ≈ active/dx + 48 CPs.
    let ref_budget = active / dx.max(1) + 64;
    let ref_u32_off = h_u32_off + h_u32_need;
    let ref_u32_need = (ref_budget + 1) / 2;
    let prbs_u32_off = ref_u32_off + ref_u32_need;
    let prbs_u32_need = (active + 3) / 4;
    if prbs_u32_off + prbs_u32_need > words.len() {
        defmt::warn!("l1dec: no room for subsequent scratch");
        return n_cells;
    }

    // Build prbs once. Keep a raw base so later helpers don't re-borrow `words`.
    let words_ptr = words.as_mut_ptr();
    let words_len = words.len();
    {
        let prbs = unsafe {
            core::slice::from_raw_parts_mut(words_ptr.add(prbs_u32_off) as *mut u8, active)
        };
        fill_pilot_prbs(prbs);
    }
    let prbs_base = prbs_u32_off * 4;
    let ref_base_u16 = ref_u32_off * 2;

    let w = -2.0 * PI * cap.cfo / SYSTEM_RATE as f32;
    let step_r = trig::cis_f32(w);

    let mut sym_n = 1usize;
    while sym_n < n_preamble.max(2).min(1 + sub.n_packed as usize)
        && n_cells < need_cells
        && n_cells < cells.len()
    {
        let pack_off = (sym_n - 1) * sub.n_board_keep;
        // Resample board-rate pack → system-rate FFT body in words[0..fft).
        let off = (sub.sym_rel as isize + sub.best_dt) as usize;
        let mut rot = trig::cis_f32(w * gi as f32);
        for k in 0..fft {
            let (j, f) = resample_jk(gi, k);
            let j0 = (off + j.min(sub.n_board_sym.saturating_sub(1))).min(sub.n_board_keep - 1);
            let j1 =
                (off + (j + 1).min(sub.n_board_sym.saturating_sub(1))).min(sub.n_board_keep - 1);
            let mut a = load_pack_i8(cells, pack_cell0, pack_off + j0);
            let mut b = load_pack_i8(cells, pack_cell0, pack_off + j1);
            if sub.best_conj {
                a = Complex32::new(a.re, -a.im);
                b = Complex32::new(b.re, -b.im);
            }
            let c = a * (1.0 - f) + b * f;
            unsafe {
                let wslice = core::slice::from_raw_parts_mut(words_ptr, words_len);
                store_c(wslice, k, c * rot);
            }
            rot = rot * step_r;
        }
        let inv_sqrt = 1.0 / super::trig::sqrtf(fft as f32);
        {
            let buf = unsafe { core::slice::from_raw_parts_mut(words_ptr as *mut Complex32, fft) };
            fft_inplace(buf);
            for s in buf.iter_mut() {
                *s *= inv_sqrt;
            }
        }

        // Build H for this symbol.
        let hq = {
            let h_slice: &mut [u16] = unsafe {
                core::slice::from_raw_parts_mut(words_ptr.add(h_u32_off) as *mut u16, n_data)
            };
            build_freq_h(fft, n_data, sym_n, h_slice)
        };
        if hq < n_data {
            defmt::warn!(
                "l1dec: subsequent H short q={=usize} want={=usize}",
                hq,
                n_data
            );
            break;
        }

        // Collect ref indices + mean |H|².
        let mut n_ref = 0usize;
        let mut mean_h2 = 0.0f32;
        let mut n_mean = 0usize;
        let ref_bytes =
            unsafe { core::slice::from_raw_parts_mut(words_ptr as *mut u8, words_len * 4) };
        for i in 0..active {
            let is_pp = i % dx == 0;
            let is_c = is_cp_at(i);
            if !is_pp && !is_c {
                continue;
            }
            let o = (ref_base_u16 + n_ref) * 2;
            if o + 1 < ref_bytes.len() {
                let b = (i as u16).to_le_bytes();
                ref_bytes[o] = b[0];
                ref_bytes[o + 1] = b[1];
            }
            n_ref += 1;
            if n_mean < 128 || n_mean % 4 == 0 {
                let pb = ref_bytes[prbs_base + i];
                let s = if pb == 0 { 1.0 } else { -1.0 };
                let amp = if is_pp { mode.pilot_amp() } else { CP_AMP };
                let known = Complex32::new(amp * s, 0.0);
                let rx = unsafe {
                    load_c(
                        core::slice::from_raw_parts(words_ptr, words_len),
                        bin_active(fft, active, i),
                    )
                };
                let h = rx / known;
                mean_h2 += h.re * h.re + h.im * h.im;
                n_mean += 1;
            }
        }
        mean_h2 /= n_mean.max(1) as f32;
        let scale_h = if mean_h2 > 1e-20 { 1.0 / mean_h2 } else { 1.0 };

        let w_imm = unsafe { core::slice::from_raw_parts(words_ptr, words_len) };
        let bytes_imm =
            unsafe { core::slice::from_raw_parts(words_ptr as *const u8, words_len * 4) };
        let ref_at = |r: usize| -> usize {
            let o = (ref_base_u16 + r) * 2;
            u16::from_le_bytes([bytes_imm[o], bytes_imm[o + 1]]) as usize
        };
        let known_at = |active_i: usize| -> Complex32 {
            let s = if bytes_imm[prbs_base + active_i] == 0 {
                1.0
            } else {
                -1.0
            };
            let amp = if active_i % dx == 0 {
                mode.pilot_amp()
            } else {
                CP_AMP
            };
            Complex32::new(amp * s, 0.0)
        };
        let pilot_h_at = |active_i: usize| -> Complex32 {
            load_c(w_imm, bin_active(fft, active, active_i)) / known_at(active_i)
        };

        let ref_step = if n_ref > 512 { 2 } else { 1 };
        let mut n0_sym = 0.0f32;
        let mut n_n0 = 0usize;
        let mut ri = ref_step;
        while ri + ref_step < n_ref {
            let di = ref_at(ri);
            let a = ref_at(ri - ref_step);
            let b = ref_at(ri + ref_step);
            let ha = pilot_h_at(a);
            let hb = pilot_h_at(b);
            let h_interp = if b == a {
                ha
            } else {
                let t = (di - a) as f32 / (b - a) as f32;
                ha * (1.0 - t) + hb * t
            };
            let rx = load_c(w_imm, bin_active(fft, active, di));
            let e = rx - h_interp * known_at(di);
            n0_sym += e.re * e.re + e.im * e.im;
            n_n0 += 1;
            ri += ref_step;
        }
        n0_sym /= n_n0.max(1) as f32;

        // The pack was fully read into the FFT above, so its CELLS region may be
        // overwritten.
        let room = cells.len().saturating_sub(n_cells);
        let n_keep = room.min(n_data).min(need_cells.saturating_sub(n_cells));
        if n_keep == 0 {
            break;
        }
        // Zero output region first.
        for c in cells.iter_mut().skip(n_cells).take(n_keep) {
            *c = Complex32::new(0.0, 0.0);
        }

        let mut r = 0usize;
        let mut n = 0usize; // data-carrier ordinal
        for i in 0..active {
            if i % dx == 0 || is_cp_at(i) {
                continue;
            }
            if n >= n_keep {
                break;
            }
            let dest = h_from_words(w_imm, h_u32_off, n) as usize;
            if dest < n_keep {
                while r + 1 < n_ref && ref_at(r + 1) <= i {
                    r += 1;
                }
                let h = if n_ref == 0 {
                    Complex32::new(1.0, 0.0)
                } else if i <= ref_at(0) {
                    pilot_h_at(ref_at(0))
                } else if i >= ref_at(n_ref - 1) {
                    pilot_h_at(ref_at(n_ref - 1))
                } else {
                    let a = ref_at(r);
                    let b = ref_at(r + 1);
                    let ha = pilot_h_at(a);
                    let hb = pilot_h_at(b);
                    if b == a {
                        ha
                    } else {
                        let t = (i - a) as f32 / (b - a) as f32;
                        ha * (1.0 - t) + hb * t
                    }
                };
                cells[n_cells + dest] =
                    load_c(w_imm, bin_active(fft, active, i)) * h.conj() * scale_h;
            }
            n += 1;
        }
        n_cells += n_keep;
        // Blend subsequent-pilot N0 into the capture metrics (cell-count weights).
        let w0 = cap.n_cells.max(1) as f32;
        let w1 = n_keep.max(1) as f32;
        let w = w0 + w1;
        if n_n0 > 0 && n0_sym.is_finite() && mean_h2.is_finite() {
            cap.n0 = (cap.n0 * w0 + n0_sym * w1) / w;
            cap.mean_h2 = (cap.mean_h2 * w0 + mean_h2 * w1) / w;
        }
        defmt::info!(
            "l1dec: subsequent sym={=usize} cred={=u8} data={=usize} wrote={=usize} total={=usize} n0={=f32} mean_h2={=f32}",
            sym_n,
            cred,
            n_data,
            n_keep,
            n_cells,
            n0_sym,
            mean_h2
        );
        sym_n += 1;
    }
    n_cells
}

/// Full front-end. `words` is the ADC capture (offset-binary packed). Overwritten.
///
/// `rf_hz` sizes the CFO search as ppm·RF (see [`cfo_search_span_hz`]).
/// Symbol 0 is equalized into `cells`. Subsequent preamble IQ is packed into
/// free CELLS for Cred-aware EQ after L1B ([`append_subsequent`]).
pub fn capture_to_cells(
    mode: PreambleMode,
    words: &mut [u32],
    p0_idx: usize,
    cells: &mut [Complex32],
    prior_cfo_hz: Option<f32>,
    rf_hz: u32,
    hint: OfdmHint,
) -> Option<OfdmCapture> {
    let fft = mode.fft;
    let gi = mode.gi;
    let n = words.len();
    let scale_b = BOARD_RATE as f64 / SYSTEM_RATE as f64;
    let t_start = super::time_us();
    // Locked: the last searched decode validated this prior, so the one-trial
    // pilot path may run and the GI search need not probe the +-period folds.
    let fast_state = unsafe { &mut *core::ptr::addr_of_mut!(FAST_STATE) };
    let fast_candidate = prior_cfo_hz.is_some_and(|p| p.is_finite())
        && fast_state.baseline > 0.0
        && fast_state.run < FAST_RESEARCH_EVERY;

    let peak_index = p0_idx.saturating_sub(detect::CP_LEN_6250);
    let coarse_raw = bootstrap_coarse_cfo(words, peak_index);
    let period = bootstrap_cfo_period_hz();
    let span = cfo_search_span_hz(rf_hz);
    // Period-aware unwrap: principal CP phase → outer alias when in wrap zone.
    let coarse = prefer_unwrapped_coarse_for_span(coarse_raw, span);
    // Folds of `period` that fit in the ppm span (at least 1, at most 3).
    // GI tries every fold. Pilot CFO tries them when there is no warm prior,
    // or the warm prior scores below 0.50.
    let max_alias = {
        let m = libm::floorf(span / period) as i32;
        m.clamp(1, 3)
    };

    let b_lo = p0_idx + ((11_000.0 * scale_b) as usize).saturating_sub(64);
    // Room for the GI search plus several 8K preamble symbols of L1D spill: use
    // everything left in the capture.
    let n_src = n.saturating_sub(b_lo);
    if n_src < 12_000 {
        return None;
    }

    // --- GI: few candidates, strong early-exit (each try is expensive) ---
    const GI_GOOD_ENOUGH: f32 = 0.18;
    // When every alias is noise-like, pure max-GI picks a random fold (
    // ch7: track cfo≈−800 Hz, L1 latched ≈−3950 = −800−P). Prefer the fold
    // nearest the bootstrap anchor unless another alias is clearly stronger.
    const GI_AMBIG_FRAC: f32 = 0.85;
    const GI_CLEAR_WIN: f32 = 0.04;
    let mut gi_cands: [f32; 8] = [0.0; 8];
    let mut n_gi = 0usize;
    let mut push_gi = |c: f32| {
        if libm::fabsf(c) > span + period {
            return;
        }
        for i in 0..n_gi {
            if libm::fabsf(gi_cands[i] - c) < 100.0 {
                return;
            }
        }
        if n_gi < gi_cands.len() {
            gi_cands[n_gi] = c;
            n_gi += 1;
        }
    };
    // Warm prior is already period-aware (seed unwrap or pilot refine) — do not
    // re-apply prefer_unwrapped (would flip +1.85 kHz back to −1.15 kHz).
    // Cold path uses `coarse` (outer unwrap of principal CP phase).
    let base_prior = prior_cfo_hz.unwrap_or(coarse);
    // Anchor for ambiguous-GI tie-break: bootstrap CP phase (unwrapped) when
    // prior is missing or wildly off the coarse; else the warm prior.
    let gi_anchor = {
        let a = prior_cfo_hz.unwrap_or(coarse);
        if a.is_finite() && coarse.is_finite() && libm::fabsf(a - coarse) > 1.5 * period {
            // The prior may sit on a bad fold: trust this capture's coarse.
            coarse
        } else {
            a
        }
    };
    push_gi(base_prior);
    for k in 1..=max_alias {
        let dk = k as f32 * period;
        push_gi(base_prior - dk);
        push_gi(base_prior + dk);
    }
    push_gi(coarse);
    push_gi(coarse - period);
    push_gi(coarse + period);
    // Principal value stays a candidate if outer unwrap was wrong.
    push_gi(coarse_raw);

    // Per-candidate results so we can re-pick by anchor when GI is ambiguous.
    let mut gi_pre_v = [0.0f32; 8];
    let mut gi_norm_v = [0.0f32; 8];
    let mut gi_sym_v = [0usize; 8];
    let mut gi_resid_v = [0.0f32; 8];
    let mut n_gi_ok = 0usize;

    let mut best_gi_pre = base_prior;
    let mut best_sym = 0usize;
    let mut best_gi_norm = -1.0f32;
    let mut best_resid = 0.0f32;
    let mut any_gi = false;
    // Do not early-exit until base_prior and its ±1 period folds have been
    // tried (first 3 pushes). A warm wrong-fold prior can trap GI on a
    // mediocre peak and never probe the true bootstrap alias.
    // Locked, the warm prior goes first and a good peak there is enough: each
    // candidate is ~22 ms. A weak peak still walks the rest of the list.
    let min_gi_before_exit = if fast_candidate { 1 } else { 3usize.min(n_gi) };
    for i in 0..n_gi {
        let gi_pre = gi_cands[i];
        if let Some((sym_b0, gi_norm, resid)) =
            gi_search_board_live(mode, words, b_lo, gi_pre, n_src)
        {
            if n_gi_ok < gi_pre_v.len() {
                gi_pre_v[n_gi_ok] = gi_pre;
                gi_norm_v[n_gi_ok] = gi_norm;
                gi_sym_v[n_gi_ok] = sym_b0;
                gi_resid_v[n_gi_ok] = resid;
                n_gi_ok += 1;
            }
            if gi_norm > best_gi_norm {
                best_gi_norm = gi_norm;
                best_gi_pre = gi_pre;
                best_sym = sym_b0;
                best_resid = resid;
                any_gi = true;
            }
            // First good enough peak wins after the period-fold set is covered.
            if gi_norm >= GI_GOOD_ENOUGH && (i + 1) >= min_gi_before_exit {
                break;
            }
        }
    }
    if !any_gi {
        return None;
    }
    let t_gi_done = super::time_us();
    // Ambiguous / weak GI: all aliases look like noise → pick nearest to anchor
    // among near-best (within GI_AMBIG_FRAC of max). A clear win (best beats
    // next by GI_CLEAR_WIN) keeps pure max even if weak.
    if best_gi_norm < GI_GOOD_ENOUGH && n_gi_ok > 1 && gi_anchor.is_finite() {
        let mut second = -1.0f32;
        for j in 0..n_gi_ok {
            let g = gi_norm_v[j];
            if g < best_gi_norm - 1e-6 && g > second {
                second = g;
            }
        }
        let clear = second < 0.0 || (best_gi_norm - second) >= GI_CLEAR_WIN;
        if !clear {
            let thr = best_gi_norm * GI_AMBIG_FRAC;
            let mut pick = 0usize;
            let mut best_d = f32::INFINITY;
            for j in 0..n_gi_ok {
                if gi_norm_v[j] < thr {
                    continue;
                }
                let d = libm::fabsf(gi_pre_v[j] - gi_anchor);
                if d < best_d {
                    best_d = d;
                    pick = j;
                }
            }
            if gi_pre_v[pick] != best_gi_pre {
                defmt::info!(
                    "l1dec: GI ambiguous max={=f32} → anchor fold pre={=f32} (was {=f32}) anchor={=f32}",
                    best_gi_norm,
                    gi_pre_v[pick],
                    best_gi_pre,
                    gi_anchor
                );
                best_gi_pre = gi_pre_v[pick];
                best_gi_norm = gi_norm_v[pick];
                best_sym = gi_sym_v[pick];
                best_resid = gi_resid_v[pick];
            }
        }
    }
    let gi_pre = best_gi_pre;
    let sym_b0 = best_sym;
    let gi_norm = best_gi_norm;
    let resid = best_resid;
    let total0 = gi_pre + resid;

    let n_board_sym = ((fft + gi) as f64 * scale_b) as usize + 8;
    let margin_b = 20usize;
    if sym_b0 < margin_b || sym_b0 + n_board_sym + margin_b > n_src {
        return None;
    }

    let n_board_keep = n_board_sym + 2 * margin_b;
    let pack_words = (n_board_keep + 1) / 2;
    let pack_base = words.len() - pack_words;
    if pack_base < 2 * fft {
        defmt::error!(
            "l1dec: CAP overflow front={=usize} pack_base={=usize} fft={=usize}",
            2 * fft,
            pack_base,
            fft
        );
        return None;
    }

    let pack_src0 = sym_b0 - margin_b;
    for i in 0..n_board_keep {
        let c = detect::mix_word(words[b_lo + pack_src0 + i]);
        store_i8_pair(words, pack_base, i, c);
    }
    let sym_rel = margin_b;

    let step = SYSTEM_RATE as f32 / (2.0 * fft as f32);
    let mut best_score = -1.0f32;
    let mut best_cfo = total0;
    let mut best_dt = 0isize;
    let mut best_conj = false;
    let mut best_in_place = false;

    let n_fft = Cell::new(0u8);
    let score_one = |words: &mut [u32], dt: isize, cfo: f32, conj: bool| -> f32 {
        n_fft.set(n_fft.get().saturating_add(1));
        let off = (sym_rel as isize + dt) as usize;
        let w = -2.0 * PI * cfo / SYSTEM_RATE as f32;
        let step_r = trig::cis_f32(w);
        let rot = trig::cis_f32(w * gi as f32);
        resample_derotate(words, pack_base, off, gi, fft, n_board_sym, n_board_keep, conj, rot, step_r);
        fft_and_coherence(mode, words)
    };

    const GOOD_SCORE: f32 = 0.45;
    const GREAT_SCORE: f32 = 0.55;
    /// Warm prior at or above this skips the ±period pilot-CFO folds.
    const WARM_OK: f32 = 0.50;

    // --- Pilot CFO: 32K FFT per seed. Warm prior ±1 bin first; aliases only if junk. ---
    let mut seeds: [f32; 10] = [0.0; 10];
    let mut n_seeds = 0usize;
    let min_sep = 0.25 * step;
    let warm = prior_cfo_hz.filter(|p| p.is_finite());
    if let Some(p) = warm {
        push_cfo_seed(&mut seeds, &mut n_seeds, p, span, period, min_sep);
        push_cfo_seed(&mut seeds, &mut n_seeds, p - step, span, period, min_sep);
        push_cfo_seed(&mut seeds, &mut n_seeds, p + step, span, period, min_sep);
    } else {
        push_cfo_seed(&mut seeds, &mut n_seeds, total0, span, period, min_sep);
        push_cfo_seed(
            &mut seeds,
            &mut n_seeds,
            total0 - step,
            span,
            period,
            min_sep,
        );
        push_cfo_seed(
            &mut seeds,
            &mut n_seeds,
            total0 + step,
            span,
            period,
            min_sep,
        );
        for k in 1..=max_alias {
            let dk = k as f32 * period;
            push_cfo_seed(&mut seeds, &mut n_seeds, total0 - dk, span, period, min_sep);
            push_cfo_seed(&mut seeds, &mut n_seeds, total0 + dk, span, period, min_sep);
        }
        push_cfo_seed(&mut seeds, &mut n_seeds, gi_anchor, span, period, min_sep);
        push_cfo_seed(&mut seeds, &mut n_seeds, coarse, span, period, min_sep);
    }

    // Locked path. Each trial is a full resample + 32K FFT (~107 ms), and the
    // search below spends 5-7 of them even when the warm prior is already
    // right: one for the prior, then symbol-time steps and a re-FFT of the
    // winner. A window that is a sample or two off inside the guard interval
    // is only a phase slope across carriers, which the equalizer removes, so
    // once the prior scores well and as well as the last searched decode the
    // time search is skipped. The pilot residual fit below still tracks CFO.
    // Every `FAST_RESEARCH_EVERY`th decode searches again to refresh the
    // baseline, as does any trial that falls short of it.
    let mut fast = false;
    if let Some(p) = warm {
        if fast_candidate {
            let s = score_one(words, 0, p, false);
            if s >= GREAT_SCORE && s >= FAST_KEEP * fast_state.baseline {
                best_score = s;
                best_cfo = p;
                best_in_place = true;
                fast = true;
                fast_state.run += 1;
            } else {
                defmt::info!(
                    "l1dec: fast path miss score={=f32} baseline={=f32}",
                    s,
                    fast_state.baseline
                );
            }
        }
    }

    let mut seed_score = [-1.0f32; 10];
    let n_first = if fast { 0 } else { n_seeds };
    for i in 0..n_first {
        let cfo = seeds[i];
        let s = score_one(words, 0, cfo, false);
        seed_score[i] = s;
        if s > best_score {
            best_score = s;
            best_cfo = cfo;
            best_in_place = true;
        } else {
            best_in_place = false;
        }
        if best_score >= GREAT_SCORE {
            break;
        }
    }
    if warm.is_some() && best_score < WARM_OK {
        push_cfo_seed(&mut seeds, &mut n_seeds, total0, span, period, min_sep);
        push_cfo_seed(
            &mut seeds,
            &mut n_seeds,
            total0 - step,
            span,
            period,
            min_sep,
        );
        push_cfo_seed(
            &mut seeds,
            &mut n_seeds,
            total0 + step,
            span,
            period,
            min_sep,
        );
        for k in 1..=max_alias {
            let dk = k as f32 * period;
            push_cfo_seed(&mut seeds, &mut n_seeds, total0 - dk, span, period, min_sep);
            push_cfo_seed(&mut seeds, &mut n_seeds, total0 + dk, span, period, min_sep);
        }
        push_cfo_seed(&mut seeds, &mut n_seeds, gi_anchor, span, period, min_sep);
        push_cfo_seed(&mut seeds, &mut n_seeds, coarse, span, period, min_sep);
        if n_seeds > n_first && best_score < GREAT_SCORE {
            for i in n_first..n_seeds {
                let cfo = seeds[i];
                let s = score_one(words, 0, cfo, false);
                seed_score[i] = s;
                if s > best_score {
                    best_score = s;
                    best_cfo = cfo;
                    best_in_place = true;
                } else {
                    best_in_place = false;
                }
                if best_score >= GREAT_SCORE {
                    break;
                }
            }
        }
    }
    // Weak pilot peaks are often noise at a wrong ±P fold (job14: −3953 vs
    // track −800). Among seeds within 0.05 of best, prefer nearest to anchor.
    if best_score < GOOD_SCORE && best_score > 0.0 && gi_anchor.is_finite() {
        let thr = best_score - 0.05;
        let mut pick_cfo = best_cfo;
        let mut pick_s = best_score;
        let mut best_d = libm::fabsf(best_cfo - gi_anchor);
        for i in 0..n_seeds {
            let s = seed_score[i];
            if s < thr {
                continue;
            }
            let d = libm::fabsf(seeds[i] - gi_anchor);
            // Prefer closer to anchor; require not much worse score.
            if d + 50.0 < best_d || (d <= best_d && s > pick_s + 0.01) {
                best_d = d;
                pick_cfo = seeds[i];
                pick_s = s;
            }
        }
        if pick_cfo != best_cfo {
            defmt::info!(
                "l1dec: pilot ambiguous score={=f32} → anchor cfo={=f32} (was {=f32})",
                best_score,
                pick_cfo,
                best_cfo
            );
            best_cfo = pick_cfo;
            best_score = pick_s;
            best_in_place = false;
        }
    }

    // Fine refine: ±2 pilot bins only.
    if best_score < GREAT_SCORE {
        for k in 1i32..=2 {
            for sign in [-1.0f32, 1.0] {
                let cfo = best_cfo + sign * (k as f32) * step;
                if libm::fabsf(cfo) > span + period {
                    continue;
                }
                let s = score_one(words, 0, cfo, false);
                if s > best_score {
                    best_score = s;
                    best_cfo = cfo;
                    best_in_place = true;
                } else {
                    best_in_place = false;
                }
            }
            if best_score >= GREAT_SCORE {
                break;
            }
        }
    }

    // Symbol-time search: each step is another full FFT — keep tiny.
    let dt_span = if best_score >= GOOD_SCORE {
        2isize
    } else {
        4isize
    };
    for dt in (-dt_span..=dt_span).step_by(2) {
        if fast {
            break;
        }
        if dt == 0 {
            continue;
        }
        let s = score_one(words, dt, best_cfo, false);
        if s > best_score {
            best_score = s;
            best_dt = dt;
            best_in_place = true;
        } else {
            best_in_place = false;
        }
        if best_score >= GREAT_SCORE {
            break;
        }
    }
    for ddt in [-1isize, 1] {
        if fast {
            break;
        }
        let dt = best_dt + ddt;
        if dt.abs() > dt_span {
            continue;
        }
        let s = score_one(words, dt, best_cfo, false);
        if s > best_score {
            best_score = s;
            best_dt = dt;
            best_in_place = true;
        } else {
            best_in_place = false;
        }
    }

    if best_score < GOOD_SCORE {
        let s = score_one(words, best_dt, best_cfo, true);
        if s > best_score + 0.02 {
            best_score = s;
            best_conj = true;
            best_in_place = true;
        } else {
            best_in_place = false;
        }
    }

    // Ensure CAP holds FFT of the best trial before residual phase fit.
    if !best_in_place {
        best_score = score_one(words, best_dt, best_cfo, best_conj);
        best_in_place = true;
    }

    // --- A1: pilot phase-slope residual CFO + 1–2 re-FFT (not a dense grid) ---
    // Only when we already have a usable peak; reject tiny / multi-bin jumps.
    const REFINE_MIN_SCORE: f32 = 0.30;
    const REFINE_MIN_HZ: f32 = 5.0;
    let bin_hz = SYSTEM_RATE as f32 / fft as f32;
    let max_res_hz = 1.25 * bin_hz;
    if best_score >= REFINE_MIN_SCORE {
        for pass in 0u8..2 {
            let res = pilot_residual_cfo_hz(mode, words);
            if !(res.is_finite()
                && libm::fabsf(res) >= REFINE_MIN_HZ
                && libm::fabsf(res) <= max_res_hz)
            {
                break;
            }
            let cfo2 = best_cfo + res;
            if libm::fabsf(cfo2) > span + period {
                break;
            }
            let s2 = score_one(words, best_dt, cfo2, best_conj);
            if s2 > best_score {
                defmt::info!(
                    "l1dec: cfo residual pass={=u8} res={=f32} Hz score {=f32}->{=f32} cfo={=f32}",
                    pass,
                    res,
                    best_score,
                    s2,
                    cfo2
                );
                best_score = s2;
                best_cfo = cfo2;
                best_in_place = true;
                if best_score >= GREAT_SCORE {
                    break;
                }
            } else {
                // Restore best FFT in CAP for EQ.
                defmt::info!(
                    "l1dec: cfo residual reject pass={=u8} res={=f32} Hz score {=f32}!>{=f32}",
                    pass,
                    res,
                    s2,
                    best_score
                );
                best_score = score_one(words, best_dt, best_cfo, best_conj);
                best_in_place = true;
                break;
            }
        }
    }

    if !best_in_place {
        let _ = score_one(words, best_dt, best_cfo, best_conj);
    }
    // Symbol 0 → cells[0..dc) with flash H (even, LFSR2 init).
    let dc = mode.data_cells();
    let t_fft_done = super::time_us();
    // Cells the symbol-0 equalizer will write (same bound it applies).
    let n_cells = cells
        .len()
        .min(dc)
        .min(hint.need_cells.unwrap_or(usize::MAX));

    // Pack subsequent preamble IQ at the *end* of CELLS so the post-L1B equalizer
    // can write cells[dc0..] without clobbering it (CAP becomes the LDPC arena after
    // return).
    //
    // This must run before the symbol-0 equalizer, whose DFT channel estimate uses
    // `words[2*fft..]` as scratch and can overlap symbol 1's raw IQ.
    let board_safe = b_lo + pack_src0 >= 2 * fft;
    let mut sub = None;
    if board_safe && dc > 0 && n_cells < cells.len() && !hint.single_preamble {
        // 4 i8-pairs per Complex32 cell.
        let pack_cells = (n_board_keep + 3) / 4;
        let free_cells = cells.len() - n_cells;
        if free_cells >= pack_cells + 512 {
            // Leave headroom between equalized stream and pack for L1D cells.
            let pack_cell0 = cells.len() - pack_cells;
            let src0 = pack_src0 + n_board_sym; // symbol 1
            if src0 + n_board_keep <= n_src {
                for i in 0..n_board_keep {
                    let c = detect::mix_word(words[b_lo + src0 + i]);
                    store_pack_i8(cells, pack_cell0, i, c);
                }
                sub = Some(SubPackMeta {
                    pack_cell0,
                    n_board_keep,
                    sym_rel: margin_b,
                    best_dt,
                    best_conj,
                    n_packed: 1,
                    n_board_sym,
                });
                defmt::info!(
                    "l1dec: packed sym1 iq n={=usize} pack_cell0={=usize}",
                    n_board_keep,
                    pack_cell0
                );
            }
        } else {
            defmt::warn!(
                "l1dec: no CELLS room for sym1 pack need_cells={=usize} free={=usize}",
                pack_cells,
                free_cells
            );
        }
    }

    let t_pack_done = super::time_us();

    let (n_eq, mean_h2, n0) = equalize_ffted(mode, words, cells, hint.need_cells);
    debug_assert_eq!(n_eq, n_cells);
    let n_cells = n_eq;
    let t_eq_done = super::time_us();
    defmt::info!(
        "l1dec: pilot done score={=f32} cfo={=f32} dt={=isize} conj={} cells0={=usize} n0={=f32} mean_h2={=f32}",
        best_score,
        best_cfo,
        best_dt,
        best_conj,
        n_cells,
        n0,
        mean_h2
    );

    if !fast {
        // A searched decode sets the bar the one-trial path has to hold.
        fast_state.baseline = if best_score >= GREAT_SCORE { best_score } else { 0.0 };
        fast_state.run = 0;
    }

    Some(OfdmCapture {
        n_cells,
        gi_norm,
        cfo: best_cfo,
        sub,
        mean_h2,
        n0,
        pilot_score: best_score,
        n_fft: n_fft.get(),
        fast,
        gi_cfo: total0,
        gi_ms: (t_gi_done.wrapping_sub(t_start) / 1000) as u16,
        fft_ms: (t_fft_done.wrapping_sub(t_gi_done) / 1000) as u16,
        eq_ms: (t_eq_done.wrapping_sub(t_pack_done) / 1000) as u16,
        dft_ms: (unsafe { EQ_DFT_US } / 1000) as u16,
        pack_ms: (t_pack_done.wrapping_sub(t_fft_done) / 1000) as u16,
    })
}
