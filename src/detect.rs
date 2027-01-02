//! Bring-up DSP: ADC health + bootstrap presence (host-aligned CP acquisition).
//!
//! ## Fs/4 free mix (LIF at Fs/4)
//!
//! Real ADC samples `s[n]` (offset-binary) are multiplied by
//! `e^{-j π n / 2} = {1, -j, -1, +j}` (n = 0..3), i.e. LO
//! `cos(πn/2) − j·sin(πn/2)`:
//!
//! | n | cos | sin | mult |
//! |---|-----|-----|------|
//! | 0 |  1  |  0  | ×1   |
//! | 1 |  0  |  1  | ×(−j)|
//! | 2 | −1  |  0  | ×(−1)|
//! | 3 |  0  | −1  | ×(+j)|
//!
//! Sequences like `{0,-j,0,+j}` are only the imag LO — the real half `{1,0,-1,0}`
//! is required too. After ×LO and a length-4 sum (÷4), this collapses to:
//! `I = s0 − s2`, `Q = s3 − s1` (midscale cancels in the differences).
//!
//! ## Detection
//!
//! Host `bps-rx` requires metric floor **and** a partner CP plateau at the unique
//! symbol0→symbol1 spacing — not a lone peak above threshold (that false-alarms
//! with antenna off).

use heapless::Vec as HVec;
use num_complex::Complex32;

/// Offset-binary midscale for the AD9283 (code 128 ≈ 0 V differential).
const MIDSCALE: i32 = 128;

/// CP→body delay @ 6.25 Msps: round(2048 · 6.25/6.144) = round(2304 · 6.25/6.912).
pub const BOOTSTRAP_DELAY: usize = 2083;

/// Correlation window (host L=480 @ 6.144 → ~488 @ 6.25); must stay < CP.
pub const CORR_WINDOW: usize = 488;

/// Symbol0→symbol1 CP spacing @ 6.25 Msps.
///
/// Host rescale is round(3576 · 6.25/6.144) = round(4023 · 6.25/6.912) = 3638.
/// This constant stays 3640: on-air ch7 mode sits nearer 3656, and
/// ±[`SPACING_TOL`] still covers 3638 and 3656. Moving the gate center down
/// to 3638 clips the late mode and lets more of the early rail (~3616, a
/// second arrival) through.
pub const SYM01_SPACING: usize = 3640;

/// Tolerance on partner spacing (samples): ±24 (~±4 µs) allows for multipath.
pub const SPACING_TOL: usize = 24;

/// Wider spacing window for a pair whose peaks are both at least
/// [`SPACING_TOL_STRONG_MET`]. The CP correlation is a flat plateau and each
/// argmax wanders about ±20 samples. The symbol-0 Zadoff-Chu lag still corrects
/// the stamp.
pub const SPACING_TOL_STRONG: usize = 48;
pub const SPACING_TOL_STRONG_MET: f32 = 0.60;

/// Local-max suppression radius when collecting plateaus.
pub const PEAK_GUARD: usize = 256;

/// Metric history for the leading-edge walk. 64 keeps a 48-sample lookback
/// from the sample before the one just written (a 48-deep ring would already
/// have overwritten that slot).
const LEAD_RING: usize = 64;
/// Max walk back from the integer argmax (samples). 48 × 160 ns = 7.7 µs,
/// inside the ~582 µs symbol spacing, so the walk cannot reach the partner CP.
const LEAD_LOOKBACK: usize = 48;

/// Max plateaus kept for partner search.
const MAX_PEAKS: usize = 24;

/// Metric floor `|P|/E` to enter the peak list (local maxima only).
/// Kept moderate so real multipath boots still appear; **pair** uses a higher bar.
pub const DETECT_THRESHOLD: f32 = 0.30;

/// Both peaks of a partner pair must clear this; checking only one admits false
/// pairs. Real bootstraps typically show both at 0.5 or more.
pub const PAIR_MIN_METRIC: f32 = 0.45;

/// Stronger floor for L1 early capture.
/// Real OTA boots land ~0.5–0.8 on both CP peaks.
pub const EARLY_DUMP_THRESHOLD: f32 = 0.50;

// Spur note: an in-band harmonic of the 25 MHz ADC ENCODE clock (175 MHz in ch7,
// 550 in ch27, 600 in ch35) drives the delay-correlate metric high at every lag,
// so noise ripples can fake a 3640-spaced pair. `peak_over_mean` separates a spur
// (≈1) from a real CP plateau (≫1) *only when the spur is alone*; a real boot
// riding a spur lands at just ≈2–4, overlapping the spur range — so p/m is
// reported for diagnosis, NOT gated (a hard floor starves reception and thrashes
// the track/L1 path). Spurs are rejected downstream at the ZC signaling stage.

/// Minimum ADC peak-to-peak (offset-binary codes) to even consider RF present.
pub const MIN_PP_FOR_DETECT: u8 = 24;

/// Raise LIF amp when pp is below this (headroom for +STEP before saturating).
#[cfg(feature = "bps-track")]
pub const LIF_RAISE_PP: u8 = 48;

/// Cyclic-prefix length @ 6.25 Msps: round(520 · 6.25/6.144) = 529.
/// Host `p0` = CP start + C; device `p0_idx = peak_index + CP_LEN_6250`.
pub const CP_LEN_6250: usize = 529;

/// Samples after p0 @ 6.25 Msps the host needs for first 32K preamble + L1:
/// host needs ≥ 16_000 + 32_768 + 1_024 = 49_792 @ 6.912
/// → 49_792 · 6.25/6.912 ≈ 45_025 @ 6.25.
pub const L1_NEED_AFTER_6250: usize = 45_025;

/// True if symbol-0 A-part start `p0_idx` leaves enough room for L1 in `n` samples.
#[inline]
pub fn p0_early_enough(p0_idx: usize, n: usize) -> bool {
    n.saturating_sub(p0_idx) >= L1_NEED_AFTER_6250
}

#[derive(Debug, defmt::Format, Clone, Copy)]
pub struct AdcStats {
    pub min: u8,
    pub max: u8,
    pub mean_x256: u32,
    pub n: u32,
    pub n_rail: u32,
    pub toggling: bool,
}

impl AdcStats {
    pub fn peak_to_peak(&self) -> u8 {
        self.max.saturating_sub(self.min)
    }

    pub fn rail_fraction(&self) -> f32 {
        if self.n == 0 {
            0.0
        } else {
            self.n_rail as f32 / self.n as f32
        }
    }

    pub fn saturating(&self) -> bool {
        self.peak_to_peak() >= 220 || self.rail_fraction() > 0.005
    }

    /// IF has headroom to raise LIF amp (toggling bus, well below rails).
    /// Threshold is well under saturating pp so +STEP leaves margin.
    #[cfg(feature = "bps-track")]
    pub fn room_to_gain(&self) -> bool {
        self.toggling && self.peak_to_peak() < LIF_RAISE_PP && !self.saturating()
    }

    /// Enough IF energy that a CP peak might be real (antenna likely present).
    pub fn energy_ok(&self) -> bool {
        self.toggling && self.peak_to_peak() >= MIN_PP_FOR_DETECT
    }
}

pub fn adc_stats(words: &[u32]) -> AdcStats {
    adc_stats_strided(words, 1)
}

/// Strided ADC health stats over `words`; inspects all 4 packed bytes of every
/// `stride`-th word.
pub fn adc_stats_strided(words: &[u32], stride: usize) -> AdcStats {
    let step = stride.max(1);
    let mut min = 255u8;
    let mut max = 0u8;
    let mut sum = 0u64;
    let mut n = 0u32;
    let mut n_rail = 0u32;
    let mut idx = 0usize;
    while idx < words.len() {
        let b = words[idx].to_le_bytes();
        for s in b {
            if s < min {
                min = s;
            }
            if s > max {
                max = s;
            }
            if s == 0 || s == 255 {
                n_rail += 1;
            }
            sum += s as u64;
        }
        n += 4;
        idx += step;
    }
    let mean_x256 = if n > 0 {
        ((sum * 256) / n as u64) as u32
    } else {
        0
    };
    AdcStats {
        min,
        max,
        mean_x256,
        n,
        n_rail,
        toggling: max != min,
    }
}

#[derive(Debug, defmt::Format, Clone, Copy)]
pub struct Detection {
    /// Metric `|P|/E` at symbol-0 CP (or global peak if no partner).
    pub peak_metric: f32,
    /// Symbol-0 CP integer argmax @ 6.25 Msps (A-part = this + [`CP_LEN_6250`]).
    /// OFDM, bootstrap signaling, and coarse CFO keep this index.
    pub peak_index: usize,
    /// 50% leading edge of the symbol-0 CP plateau. Timebase stamps only.
    pub stamp_index: usize,
    /// Symbol-0 **A-part start** (`peak_index + CP_LEN_6250`); host `p0` analogue.
    pub p0_idx: usize,
    /// Mean metric over all lags (noise floor proxy).
    pub mean_metric: f32,
    /// Peak / mean (≫1 for a real plateau).
    pub peak_over_mean: f32,
    /// Sample delta to partner peak if spacing matched; else 0.
    pub partner_delta: i32,
    /// True only if metric floor + partner spacing both pass.
    pub detected: bool,
    /// `detected` and enough samples after `p0_idx` for first-preamble L1.
    pub early_for_l1: bool,
    /// Strongest other candidate peak (index, metric) — miss diagnostics.
    pub alt_index: usize,
    pub alt_metric: f32,
    pub n: usize,
}

/// One capture word → one complex sample after Fs/4 mix + ÷4.
pub fn mix_word(word: u32) -> Complex32 {
    let b = word.to_le_bytes();
    let s0 = b[0] as i32 - MIDSCALE;
    let s1 = b[1] as i32 - MIDSCALE;
    let s2 = b[2] as i32 - MIDSCALE;
    let s3 = b[3] as i32 - MIDSCALE;
    // LO {1,-j,-1,+j} then sum-4: I = s0 - s2, Q = s3 - s1
    Complex32::new((s0 - s2) as f32, (s3 - s1) as f32)
}

/// Fs/4 mix + ÷4. See module docs for LO table.
///
/// Input: packed LE words `[s0,s1,s2,s3]` time order (offset-binary u8).
#[allow(dead_code)] // host-style float path; firmware track uses mix_word streaming
pub fn mix_decimate<'a>(words: &[u32], out: &'a mut [Complex32]) -> &'a [Complex32] {
    let n = words.len().min(out.len());
    for (w, o) in words[..n].iter().zip(out[..n].iter_mut()) {
        *o = mix_word(*w);
    }
    &out[..n]
}

/// Host-aligned CP acquisition on a pre-mixed complex buffer.
///
/// Callers must also apply [`AdcStats::energy_ok`] (or RSSI) before trusting
/// `detected` when the antenna may be disconnected.
#[allow(dead_code)] // float-buffer path; track uses detect_bootstrap_words
pub fn detect_bootstrap(x: &[Complex32]) -> Detection {
    detect_bootstrap_with(|i| x[i], x.len(), false)
}

/// Same detector, mixing ADC DMA words on the fly with `i32` sliding sums
/// (no `Complex32` scratch buffer).
#[cfg(feature = "bps-track")]
pub fn detect_bootstrap_words(words: &[u32]) -> Detection {
    detect_bootstrap_words_bands(words, &[(0, usize::MAX)], false, false)
}

/// [`detect_bootstrap_words`] for a capture scheduled on a locked frame grid:
/// every pair gets the [`SPACING_TOL_STRONG`] window. Weak signals spread as
/// widely as strong ones, and the capture is already aimed at the bootstrap, so
/// the false-pair risk of a cold hunt does not apply.
#[cfg(feature = "bps-track")]
pub fn detect_bootstrap_words_locked(words: &[u32]) -> Detection {
    detect_bootstrap_words_bands(words, &[(0, usize::MAX)], true, false)
}

/// Two-band locked L1 bootstrap detector over `peak_est ± half_win` and
/// `peak_est + SYM01_SPACING ± (half_win + SPACING_TOL_STRONG)`. Skips
/// `sqrt`/div below metric `0.20` (< `PAIR_MIN_METRIC / 2`). Callers fall back
/// to [`detect_bootstrap_words_locked`] on miss.
#[cfg(feature = "bps-track")]
pub fn detect_bootstrap_words_l1_fast(
    words: &[u32],
    peak_est: usize,
    half_win: usize,
) -> Detection {
    let b0_lo = peak_est.saturating_sub(half_win);
    let b0_hi = peak_est.saturating_add(half_win);
    let p1 = peak_est.saturating_add(SYM01_SPACING);
    let hw1 = half_win.saturating_add(SPACING_TOL_STRONG);
    let b1_lo = p1.saturating_sub(hw1);
    let b1_hi = p1.saturating_add(hw1);
    let mut d = if b1_lo <= b0_hi + 1 {
        detect_bootstrap_words_bands(words, &[(b0_lo, b1_hi)], true, true)
    } else {
        detect_bootstrap_words_bands(words, &[(b0_lo, b0_hi), (b1_lo, b1_hi)], true, true)
    };
    // Reject a peak pinned near either band edge (e.g. cold schedule drift) so
    // the caller falls back to the wider prefix with full LEAD_LOOKBACK room.
    if d.detected && (d.peak_index < b0_lo + LEAD_LOOKBACK || d.peak_index + 16 > b0_hi) {
        d.detected = false;
    }
    d
}

/// One packed ADC word → integer `(I, Q)` after Fs/4 mix + sum-4.
/// `MIDSCALE` (128) cancels identically in both differences (`I, Q ∈ [-255, 255]`).
#[cfg(feature = "bps-track")]
#[inline(always)]
fn mix_word_i32(word: u32) -> (i32, i32) {
    let b = word.to_le_bytes();
    (b[0] as i32 - b[2] as i32, b[3] as i32 - b[1] as i32)
}

/// Exact integer sliding-window CP delay-and-correlate over one or more lag
/// bands `[(k_lo, k_hi), ...]` (inclusive).
///
/// Sum bounds for `L = 488` and `I, Q ∈ [-255, 255]`:
/// `|p_re|, |p_im| ≤ 488 × 2 × 255² = 63.5M < 2²⁶` and
/// `e_sum ≤ 488 × 4 × 255² = 126.9M < 2²⁷` (fits in `i32`).
#[cfg(feature = "bps-track")]
fn detect_bootstrap_words_bands(
    words: &[u32],
    bands: &[(usize, usize)],
    wide: bool,
    fast_thresh: bool,
) -> Detection {
    let n = words.len();
    let d = BOOTSTRAP_DELAY;
    let l = CORR_WINDOW;
    if n < d + l + 1 {
        return empty_detection(n);
    }

    let max_k = n - d - l;
    let mut best_metric = 0.0f32;
    let mut best_index = 0usize;
    let mut sum_metric = 0.0f32;
    let mut n_metric = 0u32;
    let mut candidates: HVec<(usize, f32, usize), MAX_PEAKS> = HVec::new();

    for &(k_lo, k_hi) in bands {
        if k_lo > max_k {
            continue;
        }
        let start = k_lo;
        let end = k_hi.min(max_k);
        if start > end {
            continue;
        }

        let mut p_re = 0i32;
        let mut p_im = 0i32;
        let mut e_sum = 0i32;
        for m in start..(start + l) {
            let (ai, aq) = mix_word_i32(words[m]);
            let (bi, bq) = mix_word_i32(words[m + d]);
            p_re += ai * bi + aq * bq;
            p_im += ai * bq - aq * bi;
            e_sum += ai * ai + aq * aq + bi * bi + bq * bq;
        }

        let mut prev_m = 0.0f32;
        let mut prev2_m = 0.0f32;
        let mut prev_k = start;
        let mut hist = [0.0f32; LEAD_RING];

        for k in start..=end {
            let metric = if e_sum > 0 {
                let pr = p_re as f32;
                let pi = p_im as f32;
                let es = e_sum as f32;
                let p2 = pr * pr + pi * pi;
                // Metric < 0.20 ⇔ 4·p2 < 0.04·es² ⇔ 100·p2 < es².
                if fast_thresh && 100.0 * p2 < es * es {
                    0.0
                } else {
                    hw_sqrtf(p2) / (0.5 * es)
                }
            } else {
                0.0
            };
            hist[k % LEAD_RING] = metric;
            sum_metric += metric;
            n_metric += 1;
            if metric > best_metric {
                best_metric = metric;
                best_index = k;
            }

            if k > start {
                let m_mid = prev_m;
                let k_mid = prev_k;
                if m_mid >= DETECT_THRESHOLD && m_mid >= prev2_m && m_mid >= metric {
                    let lead = leading_edge_from(&hist, k_mid, m_mid, start);
                    push_peak_nms(&mut candidates, k_mid, m_mid, lead, PEAK_GUARD);
                }
            }
            prev2_m = prev_m;
            prev_m = metric;
            prev_k = k;

            if k == end {
                if prev_m >= DETECT_THRESHOLD && prev_m >= prev2_m {
                    let lead = leading_edge_from(&hist, prev_k, prev_m, start);
                    push_peak_nms(&mut candidates, prev_k, prev_m, lead, PEAK_GUARD);
                }
                break;
            }

            let (dai, daq) = mix_word_i32(words[k]);
            let (dbi, dbq) = mix_word_i32(words[k + d]);
            let (aai, aaq) = mix_word_i32(words[k + l]);
            let (abi, abq) = mix_word_i32(words[k + l + d]);
            p_re += (aai * abi + aaq * abq) - (dai * dbi + daq * dbq);
            p_im += (aai * abq - aaq * abi) - (dai * dbq - daq * dbi);
            e_sum += (aai * aai + aaq * aaq + abi * abi + abq * abq)
                - (dai * dai + daq * daq + dbi * dbi + dbq * dbq);
        }
    }

    finish_detection(
        n,
        wide,
        best_metric,
        best_index,
        sum_metric,
        n_metric,
        &candidates,
    )
}

fn empty_detection(n: usize) -> Detection {
    Detection {
        peak_metric: 0.0,
        peak_index: 0,
        stamp_index: 0,
        p0_idx: CP_LEN_6250,
        mean_metric: 0.0,
        peak_over_mean: 0.0,
        partner_delta: 0,
        detected: false,
        early_for_l1: false,
        alt_index: 0,
        alt_metric: 0.0,
        n,
    }
}

/// Core CP delay-and-correlate. `sample(i)` returns the complex sample at index `i`.
#[allow(dead_code)]
fn detect_bootstrap_with<F>(sample: F, n: usize, wide: bool) -> Detection
where
    F: Fn(usize) -> Complex32,
{
    let d = BOOTSTRAP_DELAY;
    let l = CORR_WINDOW;
    if n < d + l + 1 {
        return empty_detection(n);
    }

    let last = n - d - l;
    let mut p = Complex32::new(0.0, 0.0);
    let mut e_sum = 0.0f32;
    for m in 0..l {
        let a = sample(m);
        let b = sample(m + d);
        p += a.conj() * b;
        e_sum += a.norm_sqr() + b.norm_sqr();
    }

    let mut best_metric = 0.0f32;
    let mut best_index = 0usize;
    let mut sum_metric = 0.0f32;
    let mut n_metric = 0u32;
    // (argmax, metric, leading edge) after 3-pt peak + guard NMS.
    let mut candidates: HVec<(usize, f32, usize), MAX_PEAKS> = HVec::new();
    let mut prev_m = 0.0f32;
    let mut prev2_m = 0.0f32;
    let mut prev_k = 0usize;
    // Written before the local-max test so a walk from k-1 still sees that sample.
    let mut hist = [0.0f32; LEAD_RING];

    for k in 0..=last {
        let energy = 0.5 * e_sum;
        let metric = if energy > 1e-6 {
            hw_sqrtf(p.norm_sqr()) / energy
        } else {
            0.0
        };
        hist[k % LEAD_RING] = metric;
        sum_metric += metric;
        n_metric += 1;
        if metric > best_metric {
            best_metric = metric;
            best_index = k;
        }

        // 3-point local max at k-1 (when k>=1)
        if k >= 1 {
            let m_mid = prev_m;
            let k_mid = prev_k;
            if m_mid >= DETECT_THRESHOLD && m_mid >= prev2_m && m_mid >= metric {
                let lead = leading_edge_from(&hist, k_mid, m_mid, 0);
                push_peak_nms(&mut candidates, k_mid, m_mid, lead, PEAK_GUARD);
            }
        }
        prev2_m = prev_m;
        prev_m = metric;
        prev_k = k;

        if k == last {
            if prev_m >= DETECT_THRESHOLD && prev_m >= prev2_m {
                let lead = leading_edge_from(&hist, prev_k, prev_m, 0);
                push_peak_nms(&mut candidates, prev_k, prev_m, lead, PEAK_GUARD);
            }
            break;
        }
        let drop_a = sample(k);
        let drop_b = sample(k + d);
        let add_a = sample(k + l);
        let add_b = sample(k + l + d);
        p -= drop_a.conj() * drop_b;
        p += add_a.conj() * add_b;
        e_sum -= drop_a.norm_sqr() + drop_b.norm_sqr();
        e_sum += add_a.norm_sqr() + add_b.norm_sqr();
    }

    finish_detection(
        n,
        wide,
        best_metric,
        best_index,
        sum_metric,
        n_metric,
        &candidates,
    )
}

fn finish_detection(
    n: usize,
    wide: bool,
    best_metric: f32,
    best_index: usize,
    sum_metric: f32,
    n_metric: u32,
    candidates: &HVec<(usize, f32, usize), MAX_PEAKS>,
) -> Detection {

    let mean_metric = if n_metric > 0 {
        sum_metric / n_metric as f32
    } else {
        0.0
    };
    let peak_over_mean = if mean_metric > 1e-9 {
        best_metric / mean_metric
    } else {
        0.0
    };

    // Partner at unique symbol0→symbol1 spacing. Prefer the strongest **pair**
    // (score = min of the two peaks). Report earlier peak as symbol-0 CP, but
    // gate on the weaker peak so one strong + one junk peak cannot lock.
    let mut partner_delta = 0i32;
    let mut partner_ok = false;
    let mut peak_index = best_index;
    // Unmatched detections are not stamped. A pair uses the earlier peak's edge.
    let mut stamp_index = best_index;
    let mut peak_metric = best_metric;
    let spacing = SYM01_SPACING as i32;
    let tol = SPACING_TOL as i32;
    let tol_strong = SPACING_TOL_STRONG as i32;
    let mut best_pair_score = -1.0f32;
    for i in 0..candidates.len() {
        for j in (i + 1)..candidates.len() {
            let (ia, ma, la) = candidates[i];
            let (ib, mb, lb) = candidates[j];
            let (earlier, me, lead_e, later, ml) = if ia <= ib {
                (ia, ma, la, ib, mb)
            } else {
                (ib, mb, lb, ia, ma)
            };
            let delta = (later as i32) - (earlier as i32);
            let strong = me >= SPACING_TOL_STRONG_MET && ml >= SPACING_TOL_STRONG_MET;
            if (delta - spacing).abs() > if wide || strong { tol_strong } else { tol } {
                continue;
            }
            // Both ends must look like real CPs — not one strong + one ≥0.25 noise max.
            if me < PAIR_MIN_METRIC || ml < PAIR_MIN_METRIC {
                continue;
            }
            let score = if me < ml { me } else { ml };
            if score > best_pair_score {
                best_pair_score = score;
                partner_delta = delta;
                partner_ok = true;
                peak_index = earlier;
                stamp_index = lead_e;
                // Report the **weaker** peak as metric so status is not inflated.
                peak_metric = score;
            }
        }
    }

    let p0_idx = peak_index.saturating_add(CP_LEN_6250);
    // NOTE: do **not** gate on `peak_over_mean` here. On a channel where a real
    // bootstrap coexists with a CW/clock spur (ch7 = 175 MHz, ch27 = 550 MHz),
    // the spur lifts the global mean so genuine boots land at p/m ≈ 2–4, not the
    // spur-free ≈12 — a hard p/m floor clips real detections and starves the
    // track-hit/L1 path. Spur *decodes* are rejected downstream by the bootstrap
    // ZC signaling (`l1dec::bootstrap_sig`); `peak_over_mean` is logged only.
    let detected = partner_ok && peak_metric >= PAIR_MIN_METRIC;
    // Early dump / L1 long-cap: solid pair + room after p0.
    let early_for_l1 =
        detected && peak_metric >= EARLY_DUMP_THRESHOLD && p0_early_enough(p0_idx, n);

    let mut alt_index = 0usize;
    let mut alt_metric = 0.0f32;
    for &(ci, cm, _) in candidates.iter() {
        if ci != best_index && cm > alt_metric {
            alt_metric = cm;
            alt_index = ci;
        }
    }

    Detection {
        peak_metric,
        peak_index,
        stamp_index,
        p0_idx,
        mean_metric,
        peak_over_mean,
        partner_delta,
        detected,
        early_for_l1,
        alt_index,
        alt_metric,
        n,
    }
}

/// Walk back from the integer argmax while the metric stays at least half
/// the peak. Caps at [`LEAD_LOOKBACK`] samples and never crosses `k_min`.
fn leading_edge_from(
    hist: &[f32; LEAD_RING],
    k_peak: usize,
    m_peak: f32,
    k_min: usize,
) -> usize {
    let thresh = m_peak * 0.5;
    let mut lead = k_peak;
    let max_step = LEAD_LOOKBACK.min(k_peak.saturating_sub(k_min));
    for step in 1..=max_step {
        let idx = k_peak - step;
        if hist[idx % LEAD_RING] < thresh {
            break;
        }
        lead = idx;
    }
    lead
}

fn push_peak_nms(
    peaks: &mut HVec<(usize, f32, usize), MAX_PEAKS>,
    k: usize,
    m: f32,
    lead: usize,
    guard: usize,
) {
    // Suppress if near a stronger existing peak
    for (pk, pm, _) in peaks.iter() {
        if k.abs_diff(*pk) < guard {
            if m <= *pm {
                return;
            }
        }
    }
    // Remove weaker peaks within guard
    let mut i = 0;
    while i < peaks.len() {
        if k.abs_diff(peaks[i].0) < guard && peaks[i].1 < m {
            peaks.swap_remove(i);
        } else {
            i += 1;
        }
    }
    if peaks.len() == MAX_PEAKS {
        // Drop weakest. `.1` is the metric; `.2` is the leading edge.
        if let Some((wi, _)) = peaks.iter().enumerate().min_by(|a, b| {
            a.1 .1
                .partial_cmp(&b.1 .1)
                .unwrap_or(core::cmp::Ordering::Equal)
        }) {
            if peaks[wi].1 >= m {
                return;
            }
            peaks.swap_remove(wi);
        }
    }
    let _ = peaks.push((k, m, lead));
}

/// Square root via the FPU's `vsqrt` on the M33 (`libm::sqrtf` is software
/// there). Correctly rounded either way, so results are unchanged. Same as
/// `l1dec::trig::sqrtf`, which is not built without `bps-track`.
#[inline(always)]
fn hw_sqrtf(x: f32) -> f32 {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    {
        // Through a core register and a saved s0: rustc does not accept the
        // `sreg` operand class on this target.
        let mut v = x.to_bits();
        unsafe {
            core::arch::asm!(
                "vpush {{s0}}",
                "vmov s0, {v}",
                "vsqrt.f32 s0, s0",
                "vmov {v}, s0",
                "vpop {{s0}}",
                v = inout(reg) v,
            );
        }
        f32::from_bits(v)
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none")))]
    {
        libm::sqrtf(x)
    }
}
