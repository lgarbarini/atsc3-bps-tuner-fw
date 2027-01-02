//! On-device L1-Basic / L1-Detail decode (8K / 16K / 32K, FEC modes 1–3).
//!
//! Reuses the ADC capture buffer as DSP workspace after bootstrap detect:
//! optional signaling → pack → resample one preamble symbol → FFT → equalize
//! → LDPC BP. Flash holds multi-mode OFDM tables, LDPC 3/15 + 6/15 CSR.

mod bootstrap_refs_meta;
mod bootstrap_sig;
mod fec;
mod fft;
mod mode;
mod ofdm;
mod trig;
mod ofdm_meta;
mod parse;
mod tables_ldpc;
mod tables_ldpc6;

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};
#[cfg(feature = "usb-cdc")]
use core::sync::atomic::{fence, AtomicU32};

use num_complex::Complex32;

pub use fec::basic_cell_count;

/// Preamble geometry for `ps`: (FFT, GI samples, pilot Dx, first-symbol data cells).
#[cfg(feature = "usb-cdc")]
pub fn preamble_geom(ps: u8) -> Option<(usize, usize, usize, usize)> {
    let m = PreambleMode::from_ps(ps)?;
    Some((m.fft, m.gi, m.preamble_dx(), m.data_cells()))
}
use fec::{decode_message, qpsk_llr_scale, LdpcScratch, LDPC_N, MAX_N_EDGES};
use mode::PreambleMode;
use ofdm::{append_subsequent, capture_to_cells, OfdmHint};
/// OFDM system sample rate (Hz); carrier spacing is this over the FFT size.
pub const SYSTEM_RATE_HZ: u32 = ofdm::SYSTEM_RATE;
use parse::{parse_bsid, unpack_l1basic, unpack_l1detail, L1B_SIG_BITS};
pub use parse::L1Basic;
#[cfg(feature = "usb-cdc")]
pub mod l1d_table {
    //! Full L1-Detail walk for logging (`AT+PLP`).
    pub use super::parse::{
        cod_num, fec_name, fft_name, gi_samples, mod_name, sp_dx_dy, ti_name, walk_l1detail,
        L1dItem, Packed, PlpInfo, SubframeInfo,
    };
}

/// A/321 bootstrap signaling (min_time_to_next, bsr_coefficient, preamble_structure).
pub use bootstrap_sig::{bsr_hz, BSR_ATSC3_6MHZ};
/// Re-export: bootstrap CP-phase CFO for track → L1 prior seeding.
pub use ofdm::bootstrap_coarse_cfo;
/// Re-export: symbol-0 Zadoff-Chu lag → nanoseconds added to the CP stamp.
pub use bootstrap_sig::stamp_correction_ns;
/// Re-export: ppm-based CFO search span helpers + period-aware unwrap.
pub use ofdm::{
    bootstrap_cfo_period_hz, cfo_search_span_hz, prefer_unwrapped_coarse,
    prefer_unwrapped_coarse_for_span,
};
#[allow(unused_imports)]
pub use ofdm::{CFO_SEARCH_MAX_HZ, CFO_SEARCH_PPM};
/// Max equalized cells (L1B + L1D). Sized for SRAM: 8192×Complex32 = 64 KiB.
/// 8K L1D that spills past symbol-0 reuses the remaining slots with extra
/// preamble symbols (see multi-sym append in `ofdm::capture_to_cells`).
const MAX_CELLS: usize = 8192;
/// Max L1-Detail message bits (size_bytes ≤ 256 → 2048 bits incl. CRC; pad).
const MAX_MSG_BITS: usize = 2048;

/// `L1Result::ps_src`: preamble_structure not known (no boot sig, no hint).
pub const PS_SRC_UNKNOWN: u8 = 0;
/// Forced via job `ps_hint` / `AT+PS=`.
pub const PS_SRC_HINT: u8 = 1;
/// Decoded from bootstrap ZC signaling.
pub const PS_SRC_SIGNAL: u8 = 2;

/// Result of one on-device L1 attempt (includes decode timing / BP stats).
#[derive(Clone, Copy, Debug)]
pub struct L1Result {
    pub gi_norm: f32,
    pub cfo_hz: f32,
    pub l1b_ok: bool,
    pub l1d_ok: bool,
    #[allow(dead_code)]
    pub time_info_flag: u8,
    pub sec: u32,
    pub ms: u16,
    pub us: u16,
    pub ns: u16,
    #[allow(dead_code)]
    pub bsid: Option<u16>,
    #[allow(dead_code)]
    pub detail_size: u16,
    #[allow(dead_code)]
    pub detail_cells: u32,
    /// Frame length from L1-Basic (+ L1-Detail subframes), see
    /// [`frame_length`]. `frame_ns == 0` when not computed.
    #[allow(dead_code)]
    pub frame: FrameLength,
    pub ofdm_ms: u32,
    pub l1b_ms: u32,
    pub l1d_ms: u32,
    pub total_ms: u32,
    pub bp_iters_b: u16,
    pub bp_iters_d: u16,
    pub bp_passes_b: u8,
    pub bp_passes_d: u8,
    pub syndrome_b: u16,
    pub syndrome_d: u16,
    /// Known preamble_structure (0..159), or **0xFF if unknown** (do not treat as locked).
    pub ps: u8,
    /// [`PS_SRC_UNKNOWN`] / [`PS_SRC_HINT`] / [`PS_SRC_SIGNAL`].
    pub ps_src: u8,
    pub fec_mode: u8,
    pub fft_k: u8, // fft/1024
    /// Bootstrap signaling min peak/mean quality (NaN if not attempted).
    pub boot_sig_q: f32,
    /// Decoded bootstrap signal bytes `[s0, s1, s2]` (`s2` = candidate ps).
    pub boot_sig_s: [u8; 3],
    /// Symbol-0 first-arrival lag vs `p0_idx`, in 6.144 MHz samples.
    /// NaN → discipline keeps the cyclic-prefix leading edge.
    pub zc_lag: f32,
    /// Alternate symbol-0 path lags, same reference as `zc_lag` (NaN where
    /// absent). Core 0 may stamp with one when it matches the timebase's
    /// prediction better (multipath tap flips).
    pub zc_alt: [f32; bootstrap_sig::ZC_MAX_TAPS - 1],
    /// A/321 `min_time_to_next` T_min (ms). 0 if signaling was not decoded.
    pub boot_min_time_ms: u16,
    /// Exclusive end of the next-bootstrap window (ms). 0 if unknown.
    pub boot_min_time_hi_ms: u16,
    /// 7-bit `bsr_coefficient`. `0xFF` if signaling was not decoded.
    pub boot_bsr: u8,
    /// Pilot leave-one-out N0 (0 if OFDM did not run).
    pub n0: f32,
    pub mean_h2: f32,
    /// QPSK LLR scale used for L1B (and L1D if it ran).
    pub llr_s: f32,
    /// Best preamble-pilot coherence from CFO search (0 if OFDM did not run).
    pub pilot_score: f32,
    /// Resample+FFT trials spent on preamble symbol 0.
    pub n_fft: u8,
    /// Locked one-trial OFDM path was taken.
    pub ofdm_fast: bool,
    /// Guard-interval CFO estimate for this capture (Hz).
    pub gi_cfo_hz: f32,
    /// OFDM stage split (ms): GI search, FFT trials, equalize, of which the
    /// channel estimate, and symbol-1 keep.
    pub ofdm_split_ms: [u16; 5],
}

impl L1Result {
    pub const EMPTY: Self = Self {
        gi_norm: 0.0,
        cfo_hz: 0.0,
        l1b_ok: false,
        l1d_ok: false,
        time_info_flag: 0,
        sec: 0,
        ms: 0,
        us: 0,
        ns: 0,
        bsid: None,
        detail_size: 0,
        detail_cells: 0,
        frame: FrameLength {
            mode: 0,
            len_or_offset: 0,
            excess_or_additional: 0,
            subframes: 0,
            symbols: 0,
            frame_ns: 0,
        },
        ofdm_ms: 0,
        l1b_ms: 0,
        l1d_ms: 0,
        total_ms: 0,
        bp_iters_b: 0,
        bp_iters_d: 0,
        bp_passes_b: 0,
        bp_passes_d: 0,
        syndrome_b: 0,
        syndrome_d: 0,
        ps: 0xFF,
        ps_src: PS_SRC_UNKNOWN,
        fec_mode: 0,
        fft_k: 0,
        boot_sig_q: f32::NAN,
        boot_sig_s: [0, 0, 0],
        zc_lag: f32::NAN,
        zc_alt: [f32::NAN; bootstrap_sig::ZC_MAX_TAPS - 1],
        boot_min_time_ms: 0,
        boot_min_time_hi_ms: 0,
        boot_bsr: 0xFF,
        n0: 0.0,
        mean_h2: 0.0,
        llr_s: 0.0,
        pilot_score: 0.0,
        n_fft: 0,
        ofdm_fast: false,
        gi_cfo_hz: 0.0,
        ofdm_split_ms: [0; 5],
    };

    fn fail_timed(
        gi: f32,
        cfo: f32,
        ofdm_ms: u32,
        total_ms: u32,
        mode: Option<PreambleMode>,
        ps_src: u8,
    ) -> Self {
        let mut r = Self {
            gi_norm: gi,
            cfo_hz: cfo,
            ofdm_ms,
            total_ms,
            ps_src,
            ..Self::EMPTY
        };
        if let Some(m) = mode {
            // Only claim a real ps when source is hint or air signaling.
            if ps_src == PS_SRC_HINT || ps_src == PS_SRC_SIGNAL {
                r.ps = m.ps;
            } else {
                r.ps = 0xFF;
            }
            r.fec_mode = m.fec_mode;
            r.fft_k = (m.fft / 1024) as u8;
        }
        r
    }

    fn with_boot_sig(mut self, sig: bootstrap_sig::Signaling) -> Self {
        self.boot_sig_q = sig.min_quality;
        self.boot_sig_s = sig.signal;
        self.boot_min_time_ms = sig.min_time_ms;
        self.boot_min_time_hi_ms = sig.min_time_hi_ms;
        self.boot_bsr = sig.bsr_coefficient;
        self.zc_lag = sig.zc_lag;
        self.zc_alt = sig.zc_alt;
        self
    }

    fn with_mode_ps(mut self, mode: PreambleMode, ps_src: u8) -> Self {
        self.ps_src = ps_src;
        if ps_src == PS_SRC_HINT || ps_src == PS_SRC_SIGNAL {
            self.ps = mode.ps;
        } else {
            self.ps = 0xFF;
        }
        self.fec_mode = mode.fec_mode;
        self.fft_k = (mode.fft / 1024) as u8;
        self
    }

    fn with_eq(mut self, cap: &ofdm::OfdmCapture, llr_s: f32) -> Self {
        self.n0 = cap.n0;
        self.mean_h2 = cap.mean_h2;
        self.llr_s = llr_s;
        self.pilot_score = cap.pilot_score;
        self.n_fft = cap.n_fft;
        self.ofdm_fast = cap.fast;
        self.gi_cfo_hz = cap.gi_cfo;
        self.ofdm_split_ms = [cap.gi_ms, cap.fft_ms, cap.eq_ms, cap.dft_ms, cap.pack_ms];
        self
    }
}

/// How preamble geometry was chosen for this L1 attempt.
#[derive(Clone, Copy)]
struct ResolvedMode {
    mode: PreambleMode,
    src: u8,
    /// `None` on the hint path (symbol-0 lag is measured later).
    boot_sig: Option<bootstrap_sig::Signaling>,
}

const TIMER0_TIMERAWL: *const u32 = 0x400b_0028 as *const u32;

#[inline]
fn time_us() -> u32 {
    unsafe { core::ptr::read_volatile(TIMER0_TIMERAWL) }
}

#[inline]
fn elapsed_ms(t0_us: u32) -> u32 {
    time_us().wrapping_sub(t0_us) / 1000
}

static mut CELLS: [Complex32; MAX_CELLS] = [Complex32 { re: 0.0, im: 0.0 }; MAX_CELLS];

struct CapArena<'a> {
    words: &'a mut [u32],
}

impl<'a> CapArena<'a> {
    // Word offsets of the 16-bit LDPC workspace inside CAP.
    const LLR_OFF: usize = 0;
    const POST_OFF: usize = Self::LLR_OFF + LDPC_N.div_ceil(2);
    const MSG_OFF: usize = Self::POST_OFF + LDPC_N.div_ceil(2);
    const HARD_OFF: usize = Self::MSG_OFF + MAX_N_EDGES.div_ceil(2);
    const TOTAL: usize = Self::HARD_OFF + LDPC_N.div_ceil(4);

    fn total_words() -> usize {
        Self::TOTAL
    }

    fn fits(words: &[u32]) -> bool {
        words.len() >= Self::TOTAL
    }

    fn ldpc_scratch(&mut self) -> LdpcScratch<'_> {
        let w = self.words.as_mut_ptr();
        unsafe {
            LdpcScratch {
                llr: core::slice::from_raw_parts_mut(w.add(Self::LLR_OFF) as *mut i16, LDPC_N),
                post: core::slice::from_raw_parts_mut(w.add(Self::POST_OFF) as *mut i16, LDPC_N),
                msg: core::slice::from_raw_parts_mut(
                    w.add(Self::MSG_OFF) as *mut i16,
                    MAX_N_EDGES,
                ),
                hard: core::slice::from_raw_parts_mut(w.add(Self::HARD_OFF) as *mut u8, LDPC_N),
            }
        }
    }
}

/// Outcome of preamble mode resolution (hint or bootstrap signaling).
enum ModeResolve {
    Ok(ResolvedMode),
    /// No usable mode; optional last bootstrap-sig attempt for diagnostics.
    Fail {
        boot_sig: Option<bootstrap_sig::Signaling>,
    },
}

/// Resolve preamble mode: optional hint → bootstrap signaling.
/// **No silent default** — unknown → [`ModeResolve::Fail`].
fn resolve_mode(
    words: &[u32],
    p0_idx: usize,
    ps_hint: Option<u8>,
    scratch: &mut [Complex32],
) -> ModeResolve {
    if let Some(ps) = ps_hint {
        if let Some(m) = PreambleMode::from_ps(ps) {
            if m.fec_supported() {
                defmt::info!(
                    "l1dec: ps hint={=u8} fft={=usize} gi={=usize} fec={=u8}",
                    m.ps,
                    m.fft,
                    m.gi,
                    m.fec_mode
                );
                return ModeResolve::Ok(ResolvedMode {
                    mode: m,
                    src: PS_SRC_HINT,
                    boot_sig: None,
                });
            }
            // Forced mode must not silently fall back to air sig (looks like "PS did nothing").
            defmt::warn!(
                "l1dec: ps hint={=u8} FEC mode {=u8} unsupported (need 1-3)",
                ps,
                m.fec_mode
            );
            return ModeResolve::Fail { boot_sig: None };
        }
        defmt::warn!("l1dec: ps hint={=u8} out of range", ps);
        return ModeResolve::Fail { boot_sig: None };
    }
    // Bootstrap signaling (uses samples in CAP before OFDM overwrites; scratch = CELLS).
    let peak = p0_idx.saturating_sub(crate::detect::CP_LEN_6250);
    // Raw coarse: `decode_signaling` un-wraps + probes period aliases itself.
    let cfo = bootstrap_coarse_cfo(words, peak);
    if let Some(sig) = bootstrap_sig::decode_signaling(words, p0_idx, cfo, scratch) {
        if sig.is_valid() {
            if let Some(m) = PreambleMode::from_ps(sig.preamble_structure) {
                defmt::info!(
                    "l1dec: boot sig ps={=u8} fft={=usize} gi={=usize} fec={=u8} bsr={=u8} tmin={=u16}..{=u16}ms q={=f32}",
                    m.ps,
                    m.fft,
                    m.gi,
                    m.fec_mode,
                    sig.bsr_coefficient,
                    sig.min_time_ms,
                    sig.min_time_hi_ms,
                    sig.min_quality
                );
                if m.fec_supported() {
                    return ModeResolve::Ok(ResolvedMode {
                        mode: m,
                        src: PS_SRC_SIGNAL,
                        boot_sig: Some(sig),
                    });
                }
                defmt::warn!(
                    "l1dec: ps={=u8} FEC mode {=u8} not supported (need 1-3)",
                    m.ps,
                    m.fec_mode
                );
            }
        }
        defmt::info!("l1dec: ps unknown (no boot sig / no usable hint) — skip L1 OFDM");
        return ModeResolve::Fail {
            boot_sig: Some(sig),
        };
    }
    defmt::info!("l1dec: ps unknown (no boot sig / no usable hint) — skip L1 OFDM");
    ModeResolve::Fail { boot_sig: None }
}

/// Decode L1B + L1D from an early-gated capture. **Overwrites** `words`.
///
/// `ps_hint`: if `Some`, use this preamble_structure (forced). Else require
/// bootstrap signaling. There is **no** silent default `ps=110`.
/// Last L1-Basic that led to a good L1-Detail, with the preamble structure
/// it was decoded under. Core 1 only.
static mut L1B_CACHE: Option<(u8, L1Basic)> = None;
/// Set by Core 0 on retune / re-hunt; Core 1 drops the cache at the next job.
static L1B_CACHE_DROP: AtomicBool = AtomicBool::new(false);
/// Preamble structure cached as single-symbol (`preamble_num_symbols == 0`),
/// or `0xFF` if unknown or multi-symbol.
static L1B_SINGLE_PREAMBLE_PS: AtomicU8 = AtomicU8::new(0xFF);

/// Forget the cached L1-Basic (new station). Any core.
#[allow(dead_code)]
pub fn invalidate_l1b_cache() {
    L1B_CACHE_DROP.store(true, Ordering::Release);
    L1B_SINGLE_PREAMBLE_PS.store(0xFF, Ordering::Release);
}

/// True when the last good L1-Basic for `ps` confirmed a single-symbol preamble.
pub fn single_preamble_for(ps: u8) -> bool {
    ps < 160 && L1B_SINGLE_PREAMBLE_PS.load(Ordering::Acquire) == ps
}

/// Take the cached L1-Basic for `ps`. The slot is left empty: only a good
/// L1-Detail CRC puts it back, so one bad guess costs one frame.
fn take_l1b_cache(ps: u8) -> Option<L1Basic> {
    let slot = unsafe { &mut *core::ptr::addr_of_mut!(L1B_CACHE) };
    if L1B_CACHE_DROP.swap(false, Ordering::AcqRel) {
        *slot = None;
    }
    L1B_SINGLE_PREAMBLE_PS.store(0xFF, Ordering::Release);
    match slot.take() {
        Some((p, l1b)) if p == ps => Some(l1b),
        _ => None,
    }
}

fn store_l1b_cache(ps: u8, l1b: L1Basic) {
    unsafe { *core::ptr::addr_of_mut!(L1B_CACHE) = Some((ps, l1b)) };
    let tag = if l1b.preamble_num_symbols == 0 {
        ps
    } else {
        0xFF
    };
    L1B_SINGLE_PREAMBLE_PS.store(tag, Ordering::Release);
}

#[cfg(feature = "usb-cdc")]
/// Bytes of packed L1-Detail kept for Core 0 (`MAX_MSG_BITS` / 8).
pub const L1D_RAW_BYTES: usize = MAX_MSG_BITS / 8;

/// Last good L1-Detail (CRC excluded, packed MSB-first) with the L1-Basic
/// it was parsed under. Written by Core 1, read by Core 0 through
/// [`L1D_RAW_SEQ`] (odd while a write is in progress).
#[cfg(feature = "usb-cdc")]
struct L1dRaw {
    l1b: Option<L1Basic>,
    bits: u16,
    bytes: [u8; L1D_RAW_BYTES],
}
#[cfg(feature = "usb-cdc")]
static mut L1D_RAW: L1dRaw = L1dRaw { l1b: None, bits: 0, bytes: [0; L1D_RAW_BYTES] };
#[cfg(feature = "usb-cdc")]
static L1D_RAW_SEQ: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "usb-cdc")]
fn store_l1d_raw(l1b: &L1Basic, sig: &[u8]) {
    let n = sig.len().min(MAX_MSG_BITS);
    let seq = L1D_RAW_SEQ.load(Ordering::Relaxed);
    L1D_RAW_SEQ.store(seq.wrapping_add(1), Ordering::Relaxed);
    fence(Ordering::SeqCst);
    let raw = unsafe { &mut *core::ptr::addr_of_mut!(L1D_RAW) };
    raw.bytes = [0; L1D_RAW_BYTES];
    for (i, &b) in sig[..n].iter().enumerate() {
        raw.bytes[i / 8] |= (b & 1) << (7 - i % 8);
    }
    raw.bits = n as u16;
    raw.l1b = Some(*l1b);
    fence(Ordering::SeqCst);
    L1D_RAW_SEQ.store(seq.wrapping_add(2), Ordering::Release);
}

#[cfg(feature = "usb-cdc")]
/// Copy of the last good L1-Detail: `(seq, L1-Basic, packed bytes, bits)`.
/// `None` before the first decode or if Core 1 was mid-write.
pub fn l1d_raw_snapshot(out: &mut [u8; L1D_RAW_BYTES]) -> Option<(u32, L1Basic, usize)> {
    let s1 = L1D_RAW_SEQ.load(Ordering::Acquire);
    if s1 & 1 != 0 {
        return None;
    }
    fence(Ordering::SeqCst);
    let raw = unsafe { &*core::ptr::addr_of!(L1D_RAW) };
    let l1b = unsafe { core::ptr::read_volatile(&raw.l1b) };
    let bits = unsafe { core::ptr::read_volatile(&raw.bits) } as usize;
    for (o, b) in out.iter_mut().zip(raw.bytes.iter()) {
        *o = unsafe { core::ptr::read_volatile(b) };
    }
    fence(Ordering::SeqCst);
    if L1D_RAW_SEQ.load(Ordering::Acquire) != s1 {
        return None;
    }
    Some((s1, l1b?, bits))
}

/// `rf_hz`: tuned RF center — sizes CFO search as ppm·f (see [`ofdm::cfo_search_span_hz`]).
pub fn decode_from_capture(
    words: &mut [u32],
    p0_idx: usize,
    prior_cfo_hz: Option<f32>,
    ps_hint: Option<u8>,
    rf_hz: u32,
) -> L1Result {
    let t_all = time_us();
    let cells = unsafe { &mut *core::ptr::addr_of_mut!(CELLS) };

    let (mode, ps_src, boot_sig) = match resolve_mode(words, p0_idx, ps_hint, cells) {
        ModeResolve::Ok(ResolvedMode {
            mode,
            src,
            boot_sig,
        }) => (mode, src, boot_sig),
        ModeResolve::Fail { boot_sig } => {
            // Honest fail: bootstrap may still be locked on Core0; L1 mode is not.
            let mut r = L1Result::fail_timed(0.0, 0.0, 0, elapsed_ms(t_all), None, PS_SRC_UNKNOWN);
            if let Some(sig) = boot_sig {
                r = r.with_boot_sig(sig);
            }
            return r;
        }
    };
    // Hint path skips signaling, so the stamp correlation has not run. One
    // symbol-0 matched filter at the pilot CFO (raw CP-phase if no prior).
    // Must finish before `capture_to_cells` overwrites the capture.
    let mut zc_lag = boot_sig.map(|s| s.zc_lag).unwrap_or(f32::NAN);
    let mut zc_alt = boot_sig
        .map(|s| s.zc_alt)
        .unwrap_or([f32::NAN; bootstrap_sig::ZC_MAX_TAPS - 1]);
    if ps_src == PS_SRC_HINT {
        let peak = p0_idx.saturating_sub(crate::detect::CP_LEN_6250);
        let cfo = prior_cfo_hz.unwrap_or_else(|| bootstrap_coarse_cfo(words, peak));
        let (lag, alt) = bootstrap_sig::symbol0_lags(words, p0_idx, cfo, cells);
        zc_lag = lag.unwrap_or(f32::NAN);
        zc_alt = alt;
    }
    if zc_lag.is_finite() {
        defmt::info!("l1dec: zc lag={=f32}", zc_lag);
    } else {
        defmt::info!("l1dec: zc lag abstain");
    }
    let attach = |mut r: L1Result| {
        if let Some(s) = boot_sig {
            r = r.with_boot_sig(s);
        }
        // Hint path has no signaling struct; stamp the lag measured above.
        r.zc_lag = zc_lag;
        r.zc_alt = zc_alt;
        r
    };
    if !mode.fec_supported() {
        return attach(L1Result::fail_timed(
            0.0,
            0.0,
            0,
            elapsed_ms(t_all),
            Some(mode),
            ps_src,
        ));
    }

    // L1-Basic changes every frame on a symbol-aligned station (its
    // L1B_time_offset), so it cannot be compared against a stored copy. The
    // fields L1-Detail needs do hold still, so reuse the last good set and let
    // the L1-Detail CRC judge it. A miss drops the cache and the next frame
    // decodes L1-Basic again. Skipped frames log `l1b_ms=0 bp_b=0/0`.
    // The same fields tell the OFDM stage how many cells will be read and
    // whether symbol 1 is needed.
    let cached_l1b = take_l1b_cache(mode.ps);
    let hint = match cached_l1b {
        Some(c) => OfdmHint {
            need_cells: Some(
                basic_cell_count(mode.fec_mode) + c.l1_detail_total_cells as usize,
            ),
            single_preamble: c.preamble_num_symbols == 0,
        },
        None => OfdmHint::default(),
    };

    let t0 = time_us();
    let Some(mut ofdm_cap) =
        capture_to_cells(mode, words, p0_idx, cells, prior_cfo_hz, rf_hz, hint)
    else {
        let ofdm_ms = elapsed_ms(t0);
        return attach(L1Result::fail_timed(
            0.0,
            0.0,
            ofdm_ms,
            elapsed_ms(t_all),
            Some(mode),
            ps_src,
        ));
    };
    let gi_norm = ofdm_cap.gi_norm;
    let cfo = ofdm_cap.cfo;
    let ofdm_ms = elapsed_ms(t0);

    if !CapArena::fits(words) {
        defmt::error!(
            "l1dec: CAP too small for LDPC arena need={=usize} have={=usize}",
            CapArena::total_words(),
            words.len()
        );
        return attach(
            L1Result::fail_timed(gi_norm, cfo, ofdm_ms, elapsed_ms(t_all), Some(mode), ps_src)
                .with_eq(&ofdm_cap, 0.0),
        );
    }

    let fec_b = mode.fec_mode;
    let nb = basic_cell_count(fec_b);
    if cells.len() < nb || ofdm_cap.n_cells < nb {
        return attach(
            L1Result::fail_timed(gi_norm, cfo, ofdm_ms, elapsed_ms(t_all), Some(mode), ps_src)
                .with_eq(&ofdm_cap, 0.0),
        );
    }

    // L1-Basic is 168 bits + CRC.
    let mut msg = [0u8; L1B_SIG_BITS + 32];
    let msg_bits_b = L1B_SIG_BITS + 32;
    let llr_s_b = qpsk_llr_scale(ofdm_cap.n0, ofdm_cap.mean_h2);
    defmt::info!(
        "l1dec: eq n0={=f32} mean_h2={=f32} llr_s={=f32}",
        ofdm_cap.n0,
        ofdm_cap.mean_h2,
        llr_s_b
    );
    let (l1b, st_b, l1b_ms) = if let Some(c) = cached_l1b {
        (c, fec::LdpcStats::default(), 0)
    } else {
            let t_b = time_us();
            let st_b = {
                let mut arena = CapArena { words };
                let mut sc = arena.ldpc_scratch();
                decode_message(
                    &cells[..nb],
                    msg_bits_b,
                    true,
                    fec_b,
                    llr_s_b,
                    &mut sc,
                    &mut msg[..msg_bits_b],
                )
            };
            let l1b_ms = elapsed_ms(t_b);

            if !st_b.ok {
                return attach(
                    L1Result {
                        gi_norm,
                        cfo_hz: cfo,
                        ofdm_ms,
                        l1b_ms,
                        total_ms: elapsed_ms(t_all),
                        bp_iters_b: st_b.iters,
                        bp_passes_b: st_b.passes,
                        syndrome_b: st_b.syndrome_w,
                        ..L1Result::EMPTY
                    }
                    .with_mode_ps(mode, ps_src)
                    .with_eq(&ofdm_cap, llr_s_b),
                );
            }

        (unpack_l1basic(&msg[..L1B_SIG_BITS]), st_b, l1b_ms)
    };
    let n_preamble = l1b.preamble_num_symbols as usize + 1;
    let cred = l1b.preamble_reduced_carriers;
    let papr_tr = l1b.papr_reduction == 1 || l1b.papr_reduction == 3;
    defmt::info!(
        "l1dec: L1B ok det_cells={=u32} size={=u16} n_preamble={=usize} cred={=u8} papr={=u8} time_flag={=u8}",
        l1b.l1_detail_total_cells,
        l1b.l1_detail_size_bytes,
        n_preamble,
        cred,
        l1b.papr_reduction,
        l1b.time_info_flag
    );

    // L1-Detail FEC type 0 → mode 1, 1 → mode 2, 2 → mode 3
    let fec_d = l1b.l1_detail_fec_type.saturating_add(1);
    if fec_d > 3 {
        defmt::warn!(
            "l1dec: detail FEC type {=u8} not implemented (need 0-2)",
            l1b.l1_detail_fec_type
        );
        return attach(
            L1Result {
                gi_norm,
                cfo_hz: cfo,
                l1b_ok: true,
                ofdm_ms,
                l1b_ms,
                total_ms: elapsed_ms(t_all),
                bp_iters_b: st_b.iters,
                bp_passes_b: st_b.passes,
                time_info_flag: l1b.time_info_flag,
                detail_size: l1b.l1_detail_size_bytes,
                detail_cells: l1b.l1_detail_total_cells,
                ..L1Result::EMPTY
            }
            .with_mode_ps(mode, ps_src)
            .with_eq(&ofdm_cap, llr_s_b),
        );
    }

    let msg_bits_d = l1b.l1_detail_size_bytes as usize * 8;
    if msg_bits_d < 32 || msg_bits_d > MAX_MSG_BITS {
        defmt::warn!(
            "l1dec: detail size_bytes={=u16} out of range",
            l1b.l1_detail_size_bytes
        );
        return attach(
            L1Result {
                gi_norm,
                cfo_hz: cfo,
                l1b_ok: true,
                ofdm_ms,
                l1b_ms,
                total_ms: elapsed_ms(t_all),
                bp_iters_b: st_b.iters,
                bp_passes_b: st_b.passes,
                time_info_flag: l1b.time_info_flag,
                detail_size: l1b.l1_detail_size_bytes,
                detail_cells: l1b.l1_detail_total_cells,
                ..L1Result::EMPTY
            }
            .with_mode_ps(mode, ps_src)
            .with_eq(&ofdm_cap, llr_s_b),
        );
    }

    let nd = l1b.l1_detail_total_cells as usize;
    let need = nb + nd;
    if need > MAX_CELLS || need > cells.len() {
        defmt::warn!("l1dec: need {=usize} cells > MAX", need);
        return attach(
            L1Result {
                gi_norm,
                cfo_hz: cfo,
                l1b_ok: true,
                ofdm_ms,
                l1b_ms,
                total_ms: elapsed_ms(t_all),
                bp_iters_b: st_b.iters,
                bp_passes_b: st_b.passes,
                time_info_flag: l1b.time_info_flag,
                detail_size: l1b.l1_detail_size_bytes,
                detail_cells: l1b.l1_detail_total_cells,
                ..L1Result::EMPTY
            }
            .with_mode_ps(mode, ps_src)
            .with_eq(&ofdm_cap, llr_s_b),
        );
    }

    // Cred-aware subsequent preamble EQ (overwrites LDPC arena in CAP; pack is in CELLS).
    let mut n_cells = ofdm_cap.n_cells;
    if n_cells < need && n_preamble > 1 {
        defmt::info!(
            "l1dec: multi-sym append need={=usize} have0={=usize} n_preamble={=usize} cred={=u8} pack={}",
            need,
            n_cells,
            n_preamble,
            cred,
            ofdm_cap.sub.is_some()
        );
        n_cells = append_subsequent(
            mode,
            words,
            cells,
            &mut ofdm_cap,
            cred,
            papr_tr,
            n_preamble,
            need,
        );
        defmt::info!("l1dec: multi-sym after append cells={=usize}", n_cells);
    }
    if n_cells < need {
        defmt::warn!(
            "l1dec: L1D short cells have={=usize} need={=usize} n_preamble={=usize} pack={}",
            n_cells,
            need,
            n_preamble,
            ofdm_cap.sub.is_some()
        );
        return attach(
            L1Result {
                gi_norm,
                cfo_hz: cfo,
                l1b_ok: true,
                ofdm_ms,
                l1b_ms,
                total_ms: elapsed_ms(t_all),
                bp_iters_b: st_b.iters,
                bp_passes_b: st_b.passes,
                time_info_flag: l1b.time_info_flag,
                detail_size: l1b.l1_detail_size_bytes,
                detail_cells: l1b.l1_detail_total_cells,
                ..L1Result::EMPTY
            }
            .with_mode_ps(mode, ps_src)
            .with_eq(&ofdm_cap, llr_s_b),
        );
    }

    // Block-deinterleave L1-Detail across preamble symbols (A/322 / gr-atsc3).
    // Bounce through CAP (free between subsequent EQ and L1D arena).
    deinterleave_l1_detail(&mut cells[nb..need], n_preamble, words);

    // Equalized QPSK components sit near ±1/√2. Both axes under this are an
    // erasure or a carrier the equalizer never really filled.

    let mut msg_d = [0u8; MAX_MSG_BITS];
    let llr_s_d = qpsk_llr_scale(ofdm_cap.n0, ofdm_cap.mean_h2);
    let t_d = time_us();
    let st_d = {
        let mut arena = CapArena { words };
        let mut sc = arena.ldpc_scratch();
        decode_message(
            &cells[nb..need],
            msg_bits_d,
            false,
            fec_d,
            llr_s_d,
            &mut sc,
            &mut msg_d[..msg_bits_d],
        )
    };
    let l1d_ms = elapsed_ms(t_d);
    let total_ms = elapsed_ms(t_all);

    if !st_d.ok {
        return attach(
            L1Result {
                gi_norm,
                cfo_hz: cfo,
                l1b_ok: true,
                l1d_ok: false,
                ofdm_ms,
                l1b_ms,
                l1d_ms,
                total_ms,
                bp_iters_b: st_b.iters,
                bp_iters_d: st_d.iters,
                bp_passes_b: st_b.passes,
                bp_passes_d: st_d.passes,
                syndrome_b: st_b.syndrome_w,
                syndrome_d: st_d.syndrome_w,
                time_info_flag: l1b.time_info_flag,
                detail_size: l1b.l1_detail_size_bytes,
                detail_cells: l1b.l1_detail_total_cells,
                ..L1Result::EMPTY
            }
            .with_mode_ps(mode, ps_src)
            .with_eq(&ofdm_cap, llr_s_d),
        );
    }

    store_l1b_cache(mode.ps, l1b);
    let sig = &msg_d[..msg_bits_d - 32];
    #[cfg(feature = "usb-cdc")]
    store_l1d_raw(&l1b, sig);
    let mut det = unpack_l1detail(sig, l1b.time_info_flag, l1b.l1_detail_size_bytes);
    det.bsid = parse_bsid(sig, &l1b);
    let frame = frame_length(mode, &l1b, sig);

    attach(
        L1Result {
            gi_norm,
            cfo_hz: cfo,
            l1b_ok: true,
            l1d_ok: true,
            time_info_flag: l1b.time_info_flag,
            sec: det.sec,
            ms: det.ms,
            us: det.us,
            ns: det.ns,
            bsid: det.bsid,
            detail_size: l1b.l1_detail_size_bytes,
            detail_cells: l1b.l1_detail_total_cells,
            frame,
            ofdm_ms,
            l1b_ms,
            l1d_ms,
            total_ms,
            bp_iters_b: st_b.iters,
            bp_iters_d: st_d.iters,
            bp_passes_b: st_b.passes,
            bp_passes_d: st_d.passes,
            syndrome_b: st_b.syndrome_w,
            syndrome_d: st_d.syndrome_w,
            ps: mode.ps,
            ps_src,
            fec_mode: mode.fec_mode,
            fft_k: (mode.fft / 1024) as u8,
            ..L1Result::EMPTY
        }
        .with_eq(&ofdm_cap, llr_s_d),
    )
}

/// Frame length signalled by L1-Basic, and the duration it implies.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FrameLength {
    /// `L1B_frame_length_mode` (0 time-aligned, 1 symbol-aligned).
    pub mode: u8,
    /// Mode 0: `L1B_frame_length` (5 ms units). Mode 1: `L1B_time_offset`.
    pub len_or_offset: u16,
    /// Mode 0: excess samples per symbol. Mode 1: additional samples.
    pub excess_or_additional: u16,
    /// Subframes summed (mode 1).
    pub subframes: u8,
    /// Payload OFDM symbols summed over subframes (mode 1).
    pub symbols: u32,
    /// Frame duration (ns). Mode 0: L1B_frame_length x 5 ms. Mode 1:
    /// bootstrap (2 ms) + preamble + every subframe's symbols x (FFT + GI)
    /// + additional samples, at 6.912 Msps. 0 = unknown.
    pub frame_ns: u64,
}

/// Frame duration from L1-Basic and the L1-Detail subframe loop.
fn frame_length(mode: PreambleMode, l1b: &L1Basic, sig: &[u8]) -> FrameLength {
    let mut f = FrameLength {
        mode: l1b.frame_length_mode,
        len_or_offset: l1b.frame_len_or_offset,
        excess_or_additional: l1b.excess_or_additional,
        ..FrameLength::default()
    };
    if l1b.frame_length_mode == 0 {
        f.frame_ns = l1b.frame_len_or_offset as u64 * 5_000_000;
        return f;
    }
    let fft_of = |code: u8| -> u64 {
        match code {
            0 => 8192,
            1 => 16384,
            2 => 32768,
            _ => 0,
        }
    };
    // Samples at the post-bootstrap rate (6.912 Msps for BSR N = 2).
    let pre_syms = l1b.preamble_num_symbols as u64 + 1;
    let mut samples = pre_syms * (mode.fft as u64 + mode.gi as u64);
    let mut ok = true;
    let mut add_sub = |p: &parse::SubframeParams| {
        let fft = fft_of(p.fft_size);
        let gi = parse::gi_samples(p.guard_interval) as u64;
        if fft == 0 || gi == 0 {
            ok = false;
        }
        samples += p.num_ofdm_symbols as u64 * (fft + gi);
        p.num_ofdm_symbols as u32
    };
    f.symbols = add_sub(&l1b.first_sub);
    f.subframes = 1;
    let _ = parse::walk_l1detail(sig, l1b, &mut |item| {
        if let parse::L1dItem::Subframe(sf) = item {
            if sf.index > 0 {
                f.symbols += add_sub(&sf.params);
                f.subframes += 1;
            }
        }
    });
    samples += l1b.excess_or_additional as u64;
    if ok {
        f.frame_ns = 2_000_000 + samples * 1_000_000_000 / ofdm::SYSTEM_RATE as u64;
    }
    f
}




/// Decode A/321 bootstrap signaling (ZC cyclic shifts).
///
/// Uses the L1 cell workspace as FFT scratch — call only while Core1 L1 is
/// idle (same rule as [`crate::l1_ipc::cap_l1_mut`]).
pub fn decode_boot_signaling(words: &[u32], p0_idx: usize) -> Option<bootstrap_sig::Signaling> {
    let cells = unsafe { &mut *core::ptr::addr_of_mut!(CELLS) };
    let peak = p0_idx.saturating_sub(crate::detect::CP_LEN_6250);
    let cfo = bootstrap_coarse_cfo(words, peak);
    bootstrap_sig::decode_signaling(words, p0_idx, cfo, cells)
}

// Both components below this count as a weak equalized cell (`l1d-debug`).


/// Undo L1-Detail block interleave across `n_preamble` symbols (gr-atsc3
/// framemapper). `scratch` is CAP (2×n u32 words as Complex32 bounce).
fn deinterleave_l1_detail(interleaved: &mut [Complex32], n_preamble: usize, scratch: &mut [u32]) {
    let n = interleaved.len();
    if n_preamble <= 1 || n == 0 {
        return;
    }
    let rows = n / n_preamble;
    let need_u32 = n * 2;
    if scratch.len() < need_u32 {
        defmt::warn!("l1dec: L1D deint scratch short");
        return;
    }
    let bounce =
        unsafe { core::slice::from_raw_parts_mut(scratch.as_mut_ptr() as *mut Complex32, n) };
    let mut s = 0usize;
    for i in 0..n_preamble {
        for j in 0..rows {
            bounce[j * n_preamble + i] = interleaved[s];
            s += 1;
        }
    }
    for k in rows * n_preamble..n {
        bounce[k] = interleaved[k];
    }
    interleaved.copy_from_slice(bounce);
}

/// LDPC workspace in u32 words (must fit in CAP_L1). About 56k; the OFDM
/// stage, not this, sets the CAP_L1 size (see `l1_ipc::L1_CAP_WORDS`).
#[allow(dead_code)]
pub const ARENA_U32: usize = CapArena::TOTAL;

// Compile-time: CAP must hold the LDPC arena.
const _: () = assert!(crate::l1_ipc::L1_CAP_WORDS >= ARENA_U32);
