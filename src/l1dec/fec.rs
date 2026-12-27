// Derived from gr-atsc3, Copyright 2021-2023 Ron Economos.
// SPDX-License-Identifier: GPL-3.0-or-later

//! L1 FEC decode: QPSK demap → unshorten → LDPC BP → descramble → CRC.
//!
//! L1-Basic FEC modes 1–3 and L1-Detail modes 1–3 (QPSK). Rate 3/15 (K=3240)
//! for modes 1–2 and Basic mode 3; rate 6/15 (K=6480) for Detail mode 3.

use super::tables_ldpc::{
    CHECK_PTR as CP3, CHECK_VAR as CV3, K as K3, N, N_EDGES as NE3, PBITS as PB3,
};
use super::tables_ldpc6::{
    CHECK_PTR as CP6, CHECK_VAR as CV6, K as K6, N_EDGES as NE6, PBITS as PB6,
};

const BCH_PARITY: usize = 168;
const CRC_POLY: u32 = 0x0021_0801;

/// Max edges across both LDPC rates (sizes CAP arena).
pub const MAX_N_EDGES: usize = if NE6 > NE3 { NE6 } else { NE3 };

// shortening / group tables (A/322 / gr-atsc3)
const SHORT0: [usize; 9] = [4, 1, 5, 2, 8, 6, 0, 7, 3];
const SHORT1: [usize; 9] = [7, 8, 5, 4, 1, 2, 6, 3, 0];
const SHORT2: [usize; 9] = [6, 1, 7, 8, 0, 2, 4, 3, 5];
const SHORT3: [usize; 18] = [0, 12, 15, 13, 2, 5, 7, 9, 8, 6, 16, 10, 14, 1, 17, 11, 4, 3];
const GROUP0: [usize; 36] = [
    20, 23, 25, 32, 38, 41, 18, 9, 10, 11, 31, 24, 14, 15, 26, 40, 33, 19, 28, 34, 16, 39, 27, 30,
    21, 44, 43, 35, 42, 36, 12, 13, 29, 22, 37, 17,
];
const GROUP1: [usize; 36] = [
    16, 22, 27, 30, 37, 44, 20, 23, 25, 32, 38, 41, 9, 10, 17, 18, 21, 33, 35, 14, 28, 12, 15, 19,
    11, 24, 29, 34, 36, 13, 40, 43, 31, 26, 39, 42,
];
const GROUP2: [usize; 36] = [
    9, 31, 23, 10, 11, 25, 43, 29, 36, 16, 27, 34, 26, 18, 37, 15, 13, 17, 35, 21, 20, 24, 44, 12,
    22, 40, 19, 32, 38, 41, 30, 33, 14, 28, 39, 42,
];
const GROUP3: [usize; 27] = [
    19, 37, 30, 42, 23, 44, 27, 40, 21, 34, 25, 32, 29, 24, 26, 35, 39, 20, 18, 43, 31, 36, 38, 22,
    33, 28, 41,
];

/// BB scrambler FM table (A/322), first 6312 bytes (enough for L1-Detail), built
/// at compile time.
static FM: [u8; 6312] = build_fm();

const fn build_fm() -> [u8; 6312] {
    const POLY: i32 = 0xd31c;
    let mut fm = [0u8; 6312];
    let mut sr: i32 = 0x18f;
    let mut i = 0;
    while i < fm.len() {
        fm[i] = (((sr & 0x4) << 5)
            | ((sr & 0x8) << 3)
            | ((sr & 0x10) << 1)
            | ((sr & 0x20) >> 1)
            | ((sr & 0x200) >> 6)
            | ((sr & 0x1000) >> 10)
            | ((sr & 0x2000) >> 12)
            | ((sr & 0x8000) >> 15)) as u8;
        let b = sr & 1;
        sr >>= 1;
        if b != 0 {
            sr ^= POLY;
        }
        i += 1;
    }
    fm
}

struct FecParams {
    short: &'static [usize],
    group: &'static [usize],
    nbch: usize,
    nrepeat: usize,
    npunctemp: usize,
    rate6: bool,
}

fn basic_params(fec_mode: u8) -> FecParams {
    let (nrepeat, npunctemp) = match fec_mode {
        2 => (0, 11460),
        3 => (0, 12360),
        _ => (3672, 9360),
    };
    FecParams {
        short: &SHORT0,
        group: &GROUP0,
        nbch: K3,
        nrepeat,
        npunctemp,
        rate6: false,
    }
}

fn detail_params(fec_mode: u8, nouter: usize) -> FecParams {
    match fec_mode {
        2 => FecParams {
            short: &SHORT2,
            group: &GROUP2,
            nbch: K3,
            nrepeat: 0,
            npunctemp: 2 * (K3 - nouter) + 6036,
            rate6: false,
        },
        3 => FecParams {
            short: &SHORT3,
            group: &GROUP3,
            nbch: K6,
            nrepeat: 0,
            npunctemp: (11 * (K6 - nouter)) / 16 + 4653,
            rate6: true,
        },
        _ => FecParams {
            short: &SHORT1,
            group: &GROUP1,
            nbch: K3,
            nrepeat: 2 * ((61 * nouter) / 16) - 508,
            npunctemp: (7 * (K3 - nouter)) / 2,
            rate6: false,
        },
    }
}

fn sizes(nouter: usize, p: &FecParams) -> (usize, usize, usize) {
    let nfectemp = nouter + (N - p.nbch) - p.npunctemp;
    let nfec = nfectemp.div_ceil(2) * 2;
    let npunc = p.npunctemp - (nfec - nfectemp);
    let numbits = nfec + p.nrepeat;
    let main = N - p.nbch - npunc;
    (numbits, p.nrepeat, main)
}

/// Cells occupied by L1-Basic at the given FEC mode (1..=3).
pub fn basic_cell_count(fec_mode: u8) -> usize {
    let msg_bits = 168 + 32;
    let nouter = msg_bits + BCH_PARITY;
    let p = basic_params(fec_mode);
    let (numbits, _, _) = sizes(nouter, &p);
    numbits / 2
}

fn shorten_layout(nouter: usize, nbch: usize) -> (usize, usize) {
    let npad = (nbch - nouter) / 360;
    let padbits = (nbch - nouter) - 360 * npad;
    (npad, padbits)
}

fn check_crc32(bits: &[u8]) -> bool {
    if bits.len() < 32 {
        return false;
    }
    let body = bits.len() - 32;
    let mut crc: u32 = 0xffff_ffff;
    for &bit in bits.iter().take(body) {
        let b = bit as u32 ^ ((crc >> 31) & 1);
        crc <<= 1;
        if b != 0 {
            crc ^= CRC_POLY;
        }
    }
    for n in (0..32).rev() {
        if ((crc >> n) & 1) as u8 != bits[body + (31 - n)] {
            return false;
        }
    }
    true
}

fn scramble(bits: &mut [u8]) {
    let fm = &FM;
    for i in (0..bits.len()).step_by(8) {
        if i + 8 > bits.len() {
            break;
        }
        let mut byte = 0u8;
        for j in 0..8 {
            byte = (byte << 1) | bits[i + j];
        }
        byte ^= fm[i / 8];
        for j in 0..8 {
            bits[i + j] = (byte >> (7 - j)) & 1;
        }
    }
}

// ---- LDPC graph view + decoder ---------------------------------------------

/// Check-ordered view of one code. Only these two tables are linked.
struct Graph {
    pbits: usize,
    n_edges: usize,
    check_ptr: &'static [u32],
    check_var: &'static [u16],
}

fn graph3() -> Graph {
    Graph {
        pbits: PB3,
        n_edges: NE3,
        check_ptr: &CP3,
        check_var: &CV3,
    }
}

fn graph6() -> Graph {
    Graph {
        pbits: PB6,
        n_edges: NE6,
        check_ptr: &CP6,
        check_var: &CV6,
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LdpcStats {
    pub ok: bool,
    pub iters: u16,
    pub passes: u8,
    pub syndrome_w: u16,
}

// Called once or twice per decode by the layered loop, so it stays in flash.
#[inline(never)]
fn is_codeword(g: &Graph, hard: &[u8]) -> bool {
    for r in 0..g.pbits {
        let a = g.check_ptr[r] as usize;
        let b = g.check_ptr[r + 1] as usize;
        let mut s = 0u8;
        for e in a..b {
            s ^= hard[g.check_var[e] as usize];
        }
        if s != 0 {
            return false;
        }
    }
    true
}

// Called once or twice per decode by the layered loop, so it stays in flash.
#[inline(never)]
fn syndrome_weight(g: &Graph, hard: &[u8]) -> usize {
    let mut w = 0usize;
    for r in 0..g.pbits {
        let a = g.check_ptr[r] as usize;
        let b = g.check_ptr[r + 1] as usize;
        let mut s = 0u8;
        for e in a..b {
            s ^= hard[g.check_var[e] as usize];
        }
        if s != 0 {
            w += 1;
        }
    }
    w
}

/// LLR fixed point: `Q` units per LLR, saturating at ±[`P_MAX`] (512 LLR).
const Q: f32 = 64.0;
const P_MAX: i32 = 32767;

#[inline]
fn f2i(x: f32) -> i16 {
    let y = x * Q;
    if y > 32767.0 {
        32767
    } else if y < -32767.0 {
        -32767
    } else {
        y as i16
    }
}

/// Decoder workspace, all 16-bit fixed point in `Q` units.
pub struct LdpcScratch<'a> {
    /// Channel LLR of each code bit (`N`). Kept so a retry can restart.
    pub llr: &'a mut [i16],
    /// Running posterior of each code bit (`N`).
    pub post: &'a mut [i16],
    /// Last message of each check edge (`MAX_N_EDGES`).
    pub msg: &'a mut [i16],
    pub hard: &'a mut [u8],
}

const BP_ITERS_PRIMARY: usize = 28;
const BP_ITERS_RETRY: usize = 12;
/// Min-sum scale for the primary pass: 1.0 is plain min-sum. The 0.75 normalized
/// form costs about 8 dB on heavily punctured codes (L1-Detail in FEC mode 3),
/// where each hop through punctured accumulator bits shrinks the message until it
/// rounds to zero.
const ALPHA_PRIMARY: f32 = 1.0;
/// Retry pass (small residual syndrome only): damped.
const ALPHA_RETRY: f32 = 0.75;
/// Retry only a small residual syndrome.
const RETRY_SYNDROME_MAX: usize = 16;
const ABORT_CHECK_AT: usize = 10;
/// Abort when the syndrome weight is still high at the checkpoint.
const ABORT_SYND_MIN: usize = 80;

/// Check-to-variable message clamp, in `Q` units (125 LLR). Kept well under
/// the i16 posterior range so a shortened bit (posterior pinned at +32767)
/// stays strongly positive after its own check message is subtracted.
const R_MAX: i32 = 8000;
/// Try the payload CRC once this few checks are left unsatisfied.
const EARLY_CRC_UNSAT: usize = 4;

/// Layered (row-serial) min-sum with optional normalization, integer only.
///
/// `sc.post` holds the running posterior of each bit and `sc.msg[e]` the last
/// message of check edge `e`. Each check reads the posteriors of its bits,
/// removes its own previous message, and writes the updated posterior
/// straight back, so later checks in the same iteration already see it. Only
/// `check_ptr` / `check_var` are read, in order.
///
/// The posterior signs seen on entry to each check give a running count of
/// unsatisfied checks. A zero count is confirmed with a full parity pass
/// before returning, because posteriors move during the iteration.
///
/// `crc_ok` is the early exit: once at most [`EARLY_CRC_UNSAT`] checks are
/// unsatisfied it is given the hard decisions, and a passing payload CRC ends the
/// decode. L1-Basic can sit on one unsatisfied parity check with the payload
/// already correct. That exit reports `ok = false` with the real syndrome weight.
///
/// Returns `(codeword, iterations, syndrome weight)`.
#[cfg_attr(all(target_os = "none", not(feature = "psram-tables")), link_section = ".data.ramfunc")]
#[cfg_attr(feature = "psram-tables", link_section = ".sram_text")]
#[inline(never)]
fn run_layered(
    g: &Graph,
    sc: &mut LdpcScratch<'_>,
    alpha: f32,
    max_iters: usize,
    abort_synd_min: usize,
    crc_ok: &mut dyn FnMut(&[u8]) -> bool,
) -> (bool, u16, u16) {
    // alpha as quarters: 1.0 -> 4, 0.75 -> 3.
    let alpha_q = (alpha * 4.0 + 0.5) as i32;
    let n_edges = g.n_edges;
    let post = &mut sc.post[..N];
    let msg = &mut sc.msg[..n_edges];
    post.copy_from_slice(&sc.llr[..N]);
    for m in msg.iter_mut() {
        *m = 0;
    }
    let check_ptr = &g.check_ptr[..g.pbits + 1];
    let check_var = &g.check_var[..n_edges];

    let mut ran = 0u16;
    let mut last_sw = u16::MAX;
    for it in 0..max_iters {
        let mut unsat = 0usize;
        for r in 0..g.pbits {
            let a = check_ptr[r] as usize;
            let b = check_ptr[r + 1] as usize;
            let mut neg = 0u32;
            let mut par = 0u32;
            let mut min1 = i32::MAX;
            let mut min2 = i32::MAX;
            let mut min_e = a;
            for e in a..b {
                let p = post[check_var[e] as usize] as i32;
                let q = p - msg[e] as i32;
                par ^= (p < 0) as u32;
                neg ^= (q < 0) as u32;
                let mag = q.abs();
                if mag < min1 {
                    min2 = min1;
                    min1 = mag;
                    min_e = e;
                } else if mag < min2 {
                    min2 = mag;
                }
            }
            unsat += par as usize;
            let m1 = (((min1.min(R_MAX * 2)) * alpha_q) >> 2).min(R_MAX);
            let m2 = (((min2.min(R_MAX * 2)) * alpha_q) >> 2).min(R_MAX);
            for e in a..b {
                let v = check_var[e] as usize;
                let q = post[v] as i32 - msg[e] as i32;
                let mag = if e == min_e { m2 } else { m1 };
                let r_new = if (neg ^ (q < 0) as u32) != 0 { -mag } else { mag };
                msg[e] = r_new as i16;
                post[v] = (q + r_new).clamp(-P_MAX, P_MAX) as i16;
            }
        }
        ran = ran.saturating_add(1);
        let at_abort = it + 1 == ABORT_CHECK_AT;
        let last = it + 1 == max_iters;
        let near = unsat != 0 && unsat <= EARLY_CRC_UNSAT;
        if unsat == 0 || near || at_abort || last {
            for v in 0..N {
                sc.hard[v] = (post[v] < 0) as u8;
            }
            if near && crc_ok(sc.hard) {
                let w = syndrome_weight(g, sc.hard) as u16;
                return (w == 0, ran, w);
            }
            if unsat == 0 && is_codeword(g, sc.hard) {
                return (true, ran, 0);
            }
            if at_abort || last {
                let w = syndrome_weight(g, sc.hard);
                last_sw = w as u16;
                if w == 0 {
                    return (true, ran, 0);
                }
                if at_abort {
                    if w >= abort_synd_min {
                        return (false, ran, last_sw);
                    }
                }
            }
        }
    }
    (false, ran, last_sw)
}


fn ldpc_pass(
    g: &Graph,
    sc: &mut LdpcScratch<'_>,
    alpha: f32,
    max_iters: usize,
    abort_synd_min: usize,
    passes: u8,
    base_iters: u16,
    crc_ok: &mut dyn FnMut(&[u8]) -> bool,
) -> LdpcStats {
    let (ok, iters, sw) = run_layered(g, sc, alpha, max_iters, abort_synd_min, crc_ok);
    LdpcStats {
        ok,
        iters: base_iters.saturating_add(iters),
        passes,
        syndrome_w: if ok { 0 } else { sw },
        ..Default::default()
    }
}

/// QPSK LLR scale for cells equalized as `y = rx * conj(H) / mean(|H|²)`.
///
/// `n0` is preamble-pilot noise power: discarded-tap power from the
/// guard-windowed DFT estimate, or the leave-one-out residual
/// `mean(|rx − H_interp·known|²)` when that estimate is not used.
/// Equalized-domain noise is `n0 / mean_h2`,
/// so `llr = 4 * mean_h2 / n0 * {Im, Re}` — the historical frozen `4.0` when
/// `n0 ≈ mean_h2`. Clamped so a tiny residual cannot explode i16 messages.
pub fn qpsk_llr_scale(n0: f32, mean_h2: f32) -> f32 {
    const FALLBACK: f32 = 4.0;
    const SCALE_MIN: f32 = 0.5;
    const SCALE_MAX: f32 = 32.0;
    if !(mean_h2.is_finite() && mean_h2 > 1e-20 && n0.is_finite() && n0 > 0.0) {
        return FALLBACK;
    }
    let n0_min = mean_h2 * 1e-6;
    let n0_hat = if n0 > n0_min { n0 } else { n0_min };
    let s = 4.0 * mean_h2 / n0_hat;
    if !s.is_finite() {
        FALLBACK
    } else {
        s.clamp(SCALE_MIN, SCALE_MAX)
    }
}

/// Decode one L1 FEC block. `fec_mode` is 1..=3 (QPSK). `basic` selects L1-Basic
/// vs L1-Detail shortening/group tables. `llr_scale` is [`qpsk_llr_scale`].
///
/// `ok` means the descrambled payload CRC matches. A handful of unsatisfied
/// parity checks still counts: on air those residuals sit in the parity bits
/// and the information CRC is already good. `syndrome_w` stays the real weight.
pub fn decode_message(
    cells: &[num_complex::Complex32],
    msg_bits: usize,
    basic: bool,
    fec_mode: u8,
    llr_scale: f32,
    sc: &mut LdpcScratch<'_>,
    msg_out: &mut [u8],
) -> LdpcStats {
    if msg_out.len() < msg_bits
        || sc.llr.len() < N
        || sc.post.len() < N
        || sc.hard.len() < N
        || sc.msg.len() < MAX_N_EDGES
    {
        return LdpcStats::default();
    }
    if fec_mode < 1 || fec_mode > 3 {
        return LdpcStats::default();
    }
    let nouter = msg_bits + BCH_PARITY;
    let p = if basic {
        basic_params(fec_mode)
    } else {
        detail_params(fec_mode, nouter)
    };
    let g = if p.rate6 { graph6() } else { graph3() };

    let (numbits, nrepeat, main) = sizes(nouter, &p);
    let rows = numbits / 2;
    if cells.len() < rows || numbits > N || nouter + nrepeat + main > numbits {
        return LdpcStats::default();
    }

    let scale = if llr_scale.is_finite() && llr_scale > 0.0 {
        llr_scale
    } else {
        4.0
    };
    // Received bits in transmit order, parked in `msg` (the decoder clears it).
    let chan = &mut sc.msg[..numbits];
    for j in 0..rows {
        chan[j] = f2i(cells[j].im * scale);
        chan[rows + j] = f2i(cells[j].re * scale);
    }

    let (npad, padbits) = shorten_layout(nouter, p.nbch);
    for i in 0..p.nbch {
        sc.hard[i] = 0;
    }
    {
        let short = p.short;
        for &sg in short.iter().take(npad) {
            for k in 0..360 {
                sc.hard[sg * 360 + k] = 1;
            }
        }
        for k in 0..padbits {
            sc.hard[short[npad] * 360 + k] = 1;
        }
    }

    // Information part: shortened bits are known zeros, the rest are received.
    let mut idx = 0usize;
    for i in 0..p.nbch {
        if sc.hard[i] != 0 {
            sc.llr[i] = P_MAX as i16;
        } else {
            sc.llr[i] = chan[idx];
            idx += 1;
        }
    }

    // Parity part: repeated and main parity add; punctured bits stay at 0.
    // `post` is the scratch for the group-ordered sums.
    let pbits = N - p.nbch;
    let grouped = &mut sc.post[..pbits];
    for x in grouped.iter_mut() {
        *x = 0;
    }
    for k in 0..nrepeat {
        grouped[k] = chan[nouter + k];
    }
    for k in 0..main {
        let sum = grouped[k] as i32 + chan[nouter + nrepeat + k] as i32;
        grouped[k] = sum.clamp(-P_MAX, P_MAX) as i16;
    }
    for x in sc.llr[p.nbch..N].iter_mut() {
        *x = 0;
    }
    for (j, &blk) in p.group.iter().enumerate() {
        for k in 0..360 {
            sc.llr[blk * 360 + k] = grouped[j * 360 + k];
        }
    }

    let abort_min = ABORT_SYND_MIN;
    // CRC the primary hard bits before any retry. The retry restarts from the
    // channel LLRs and would overwrite a payload that is already right.
    let mut stats = ldpc_pass(
        &g,
        sc,
        ALPHA_PRIMARY,
        BP_ITERS_PRIMARY,
        abort_min,
        1,
        0,
        &mut |hard| release_message(hard, &p, npad, padbits, msg_bits, msg_out),
    );
    if release_message(sc.hard, &p, npad, padbits, msg_bits, msg_out) {
        stats.ok = true;
    } else {
        stats.ok = false;
        let sw1 = stats.syndrome_w as usize;
        if sw1 > 0 && sw1 <= RETRY_SYNDROME_MAX {
            let stats2 = ldpc_pass(
                &g,
                sc,
                ALPHA_RETRY,
                BP_ITERS_RETRY,
                abort_min,
                2,
                stats.iters,
                &mut |hard| release_message(hard, &p, npad, padbits, msg_bits, msg_out),
            );
            if release_message(sc.hard, &p, npad, padbits, msg_bits, msg_out) {
                stats = stats2;
                stats.ok = true;
            } else if (stats2.syndrome_w as usize) < sw1 {
                stats = stats2;
                stats.ok = false;
            } else {
                stats.iters = stats2.iters;
                stats.passes = 2;
            }
        }
    }
    stats
}

/// Copy the information bits out of `sc.hard`, descramble, and test the CRC.
fn release_message(
    hard: &[u8],
    p: &FecParams,
    npad: usize,
    padbits: usize,
    msg_bits: usize,
    msg_out: &mut [u8],
) -> bool {
    let mut out_i = 0usize;
    for i in 0..p.nbch {
        let grp = i / 360;
        let off = i % 360;
        let mut shortened = false;
        for (t, &sg) in p.short.iter().enumerate() {
            if t < npad && sg == grp {
                shortened = true;
                break;
            }
            if t == npad && sg == grp && off < padbits {
                shortened = true;
                break;
            }
        }
        if !shortened && out_i < msg_bits {
            msg_out[out_i] = hard[i];
            out_i += 1;
        }
    }
    if out_i < msg_bits {
        return false;
    }
    scramble(&mut msg_out[..msg_bits]);
    check_crc32(&msg_out[..msg_bits])
}

// Re-export N for arena sizing.
pub use super::tables_ldpc::N as LDPC_N;
