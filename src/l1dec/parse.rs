// Derived from gr-atsc3, Copyright 2021-2023 Ron Economos.
// SPDX-License-Identifier: GPL-3.0-or-later

//! L1-Basic / L1-Detail field unpack (A/322) — decode path only.
// The full table walk is only logged with `usb-cdc` (`AT+PLP`).
#![cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]

/// L1-Basic signalling fields we care about for L1-Detail + TAI.
#[derive(Clone, Copy, Debug)]
pub struct L1Basic {
    pub lls_flag: u8,
    pub time_info_flag: u8,
    pub papr_reduction: u8,
    pub num_subframes: u8,
    /// Zero-based: 0 ⇒ 1 preamble OFDM symbol, 1 ⇒ 2, …
    pub preamble_num_symbols: u8,
    /// Cred for subsequent preamble symbols (0..=4). First is always Cred=4.
    pub preamble_reduced_carriers: u8,
    pub l1_detail_size_bytes: u16,
    pub l1_detail_fec_type: u8,
    pub l1_detail_total_cells: u32,
    /// `L1B_L1_Detail_content_tag`: bumps when L1-Detail content (other than
    /// the time fields) changes.
    pub content_tag: u8,
    /// `L1B_frame_length_mode`: 0 = time-aligned frame, 1 = symbol-aligned.
    pub frame_length_mode: u8,
    /// Mode 0: `L1B_frame_length` (10 bits, units of 5 ms).
    /// Mode 1: `L1B_time_offset` (16 bits).
    pub frame_len_or_offset: u16,
    /// Mode 0: `L1B_excess_samples_per_symbol` (13 bits).
    /// Mode 1: `L1B_additional_samples` (7 bits).
    pub excess_or_additional: u16,
    /// First-subframe parameters (L1-Detail signals these only for i > 0).
    pub first_sub: SubframeParams,
}

/// Per-subframe OFDM parameters, from L1-Basic for subframe 0 and from
/// L1-Detail for the rest.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SubframeParams {
    pub mimo: u8,
    pub miso: u8,
    pub fft_size: u8,
    pub reduced_carriers: u8,
    pub guard_interval: u8,
    /// Data payload OFDM symbols (signalled value + 1).
    pub num_ofdm_symbols: u16,
    pub sp_pattern: u8,
    pub sp_boost: u8,
    pub sbs_first: u8,
    pub sbs_last: u8,
}

/// Recovered L1-Detail time + optional BSID.
#[derive(Clone, Copy, Debug)]
#[allow(dead_code)] // fields retained for future L1D diagnostics
pub struct L1Detail {
    pub version: u8,
    pub num_rf: u8,
    pub time_flag: u8,
    pub sec: u32,
    pub ms: u16,
    pub us: u16,
    pub ns: u16,
    pub size_bytes: u16,
    pub bsid: Option<u16>,
}

/// A bit string: one bit per byte (decoder output) or packed MSB-first.
pub trait Bits {
    fn len(&self) -> usize;
    fn bit(&self, i: usize) -> u8;
}

impl Bits for [u8] {
    fn len(&self) -> usize {
        <[u8]>::len(self)
    }
    fn bit(&self, i: usize) -> u8 {
        self[i] & 1
    }
}

/// Bits packed MSB-first, `n` of them.
pub struct Packed<'a> {
    pub bytes: &'a [u8],
    pub n: usize,
}

impl Bits for Packed<'_> {
    fn len(&self) -> usize {
        self.n
    }
    fn bit(&self, i: usize) -> u8 {
        (self.bytes[i / 8] >> (7 - i % 8)) & 1
    }
}

struct BitReader<'a, B: Bits + ?Sized> {
    bits: &'a B,
    pos: usize,
}

impl<'a, B: Bits + ?Sized> BitReader<'a, B> {
    fn new(bits: &'a B) -> Self {
        Self { bits, pos: 0 }
    }
    fn get(&mut self, n: u32) -> u64 {
        let mut v = 0u64;
        for _ in 0..n {
            v = (v << 1) | self.bits.bit(self.pos) as u64;
            self.pos += 1;
        }
        v
    }
    fn try_get(&mut self, n: u32) -> Option<u64> {
        if self.pos + n as usize > self.bits.len() {
            return None;
        }
        Some(self.get(n))
    }
}

/// L1-Basic pack length is fixed 168 bits (before CRC).
pub const L1B_SIG_BITS: usize = 168;

pub fn unpack_l1basic(bits: &[u8]) -> L1Basic {
    let mut r = BitReader::new(bits);
    let _version = r.get(3);
    let _mimo = r.get(1);
    let lls_flag = r.get(1) as u8;
    let time_info_flag = r.get(2) as u8;
    let _ret = r.get(1);
    let papr_reduction = r.get(2) as u8;
    // A/322 L1-Basic: the 23 bits after the mode flag split 10 + 13 for a
    // time-aligned frame and 16 + 7 for a symbol-aligned one.
    let frame_length_mode = r.get(1) as u8;
    let (frame_len_or_offset, excess_or_additional) = if frame_length_mode == 0 {
        (r.get(10) as u16, r.get(13) as u16)
    } else {
        (r.get(16) as u16, r.get(7) as u16)
    };
    let num_subframes = r.get(8) as u8;
    let preamble_num_symbols = r.get(3) as u8;
    let preamble_reduced_carriers = r.get(3) as u8;
    let content_tag = r.get(2) as u8;
    let l1_detail_size_bytes = r.get(13) as u16;
    let l1_detail_fec_type = r.get(3) as u8;
    let _apm = r.get(2);
    let l1_detail_total_cells = r.get(19) as u32;
    let mimo = r.get(1) as u8;
    let miso = r.get(2) as u8;
    let fft_size = r.get(2) as u8;
    let reduced_carriers = r.get(3) as u8;
    let guard_interval = r.get(4) as u8;
    let num_ofdm_symbols = r.get(11) as u16 + 1;
    let sp_pattern = r.get(5) as u8;
    let sp_boost = r.get(3) as u8;
    let first_sub_sbs_first = r.get(1) as u8;
    let first_sub_sbs_last = r.get(1) as u8;
    let _res = r.get(48);
    L1Basic {
        lls_flag,
        time_info_flag,
        papr_reduction,
        num_subframes,
        preamble_num_symbols,
        preamble_reduced_carriers,
        l1_detail_size_bytes,
        l1_detail_fec_type,
        l1_detail_total_cells,
        content_tag,
        frame_length_mode,
        frame_len_or_offset,
        excess_or_additional,
        first_sub: SubframeParams {
            mimo,
            miso,
            fft_size,
            reduced_carriers,
            guard_interval,
            num_ofdm_symbols,
            sp_pattern,
            sp_boost,
            sbs_first: first_sub_sbs_first,
            sbs_last: first_sub_sbs_last,
        },
    }
}

pub fn unpack_l1detail(bits: &[u8], time_flag: u8, size_bytes: u16) -> L1Detail {
    let mut r = BitReader::new(bits);
    let version = r.get(4) as u8;
    let num_rf = r.get(3) as u8;
    let (sec, ms, us, ns) = match time_flag {
        0 => (0, 0, 0, 0),
        1 => (r.get(32) as u32, r.get(10) as u16, 0, 0),
        2 => (r.get(32) as u32, r.get(10) as u16, r.get(10) as u16, 0),
        _ => (
            r.get(32) as u32,
            r.get(10) as u16,
            r.get(10) as u16,
            r.get(10) as u16,
        ),
    };
    L1Detail {
        version,
        num_rf,
        time_flag,
        sec,
        ms,
        us,
        ns,
        size_bytes,
        bsid: None,
    }
}

/// One PLP's L1-Detail entry. Fields absent for this PLP's modes are 0.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PlpInfo {
    pub subframe: u8,
    pub id: u8,
    pub lls_flag: u8,
    pub layer: u8,
    pub start: u32,
    pub size: u32,
    pub scrambler_type: u8,
    pub fec_type: u8,
    /// 0xFF when `fec_type` is reserved (mod/cod not signalled).
    pub modulation: u8,
    pub code_rate: u8,
    pub ti_mode: u8,
    /// `fec_block_start` (no TI) or `CTI_fec_block_start`.
    pub fec_block_start: u32,
    pub num_channel_bonded: u8,
    /// 0 non-dispersed, 1 dispersed.
    pub plp_type: u8,
    pub num_subslices: u16,
    pub subslice_interval: u32,
    pub ti_extended: u8,
    pub cti_depth: u8,
    pub cti_start_row: u16,
    pub hti_inter_subframe: u8,
    /// Signalled value + 1.
    pub hti_num_ti_blocks: u8,
    pub hti_num_fec_blocks_max: u16,
    /// `num_fec_blocks` (first TI block if inter-subframe).
    pub hti_num_fec_blocks: u16,
    pub hti_cell_interleaver: u8,
    pub ldm_injection_level: u8,
}

/// One subframe's L1-Detail entry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SubframeInfo {
    pub index: u8,
    pub params: SubframeParams,
    pub subframe_multiplex: u8,
    pub frequency_interleaver: u8,
    pub sbs_null_cells: u16,
    /// Signalled value + 1.
    pub num_plp: u8,
}

/// Item produced by [`walk_l1detail`], in signalling order.
pub enum L1dItem<'a> {
    Subframe(&'a SubframeInfo),
    Plp(&'a PlpInfo),
}

/// Walk the full L1-Detail syntax (A/322 Table 9.8): every subframe and
/// PLP goes to `f`. Returns the trailing `L1D_bsid`, or `None` if the bits
/// run out first. `sig` excludes the CRC.
pub fn walk_l1detail<B: Bits + ?Sized>(
    sig: &B,
    l1b: &L1Basic,
    f: &mut dyn FnMut(L1dItem<'_>),
) -> Option<u16> {
    let mut r = BitReader::new(sig);
    r.try_get(4)?; // version
    let num_rf = r.try_get(3)?;
    for _ in 0..num_rf {
        r.try_get(16)?; // bonded_bsid
        r.try_get(3)?;
    }
    if l1b.time_info_flag != 0 {
        r.try_get(42)?;
        if l1b.time_info_flag != 1 {
            r.try_get(10)?;
            if l1b.time_info_flag != 2 {
                r.try_get(10)?;
            }
        }
    }
    for i in 0..=l1b.num_subframes {
        let params = if i == 0 {
            l1b.first_sub
        } else {
            let mimo = r.try_get(1)? as u8;
            let miso = r.try_get(2)? as u8;
            let fft_size = r.try_get(2)? as u8;
            let reduced_carriers = r.try_get(3)? as u8;
            let guard_interval = r.try_get(4)? as u8;
            let num_ofdm_symbols = r.try_get(11)? as u16 + 1;
            let sp_pattern = r.try_get(5)? as u8;
            let sp_boost = r.try_get(3)? as u8;
            let sbs_first = r.try_get(1)? as u8;
            let sbs_last = r.try_get(1)? as u8;
            SubframeParams {
                mimo,
                miso,
                fft_size,
                reduced_carriers,
                guard_interval,
                num_ofdm_symbols,
                sp_pattern,
                sp_boost,
                sbs_first,
                sbs_last,
            }
        };
        let mut sf = SubframeInfo { index: i, params, ..SubframeInfo::default() };
        if l1b.num_subframes > 0 {
            sf.subframe_multiplex = r.try_get(1)? as u8;
        }
        sf.frequency_interleaver = r.try_get(1)? as u8;
        if params.sbs_first != 0 || params.sbs_last != 0 {
            sf.sbs_null_cells = r.try_get(13)? as u16;
        }
        sf.num_plp = r.try_get(6)? as u8 + 1;
        f(L1dItem::Subframe(&sf));
        for _ in 0..sf.num_plp {
            let mut p = PlpInfo { subframe: i, ..PlpInfo::default() };
            p.id = r.try_get(6)? as u8;
            p.lls_flag = r.try_get(1)? as u8;
            p.layer = r.try_get(2)? as u8;
            p.start = r.try_get(24)? as u32;
            p.size = r.try_get(24)? as u32;
            p.scrambler_type = r.try_get(2)? as u8;
            p.fec_type = r.try_get(4)? as u8;
            if p.fec_type <= 5 {
                p.modulation = r.try_get(4)? as u8;
                p.code_rate = r.try_get(4)? as u8;
            } else {
                p.modulation = 0xFF;
                p.code_rate = 0xFF;
            }
            p.ti_mode = r.try_get(2)? as u8;
            match p.ti_mode {
                0 => p.fec_block_start = r.try_get(15)? as u32,
                1 => p.fec_block_start = r.try_get(22)? as u32,
                _ => {}
            }
            if num_rf > 0 {
                p.num_channel_bonded = r.try_get(3)? as u8;
                if p.num_channel_bonded > 0 {
                    r.try_get(2)?;
                    for _ in 0..=p.num_channel_bonded {
                        r.try_get(3)?;
                    }
                }
            }
            if params.mimo == 1 {
                r.try_get(3)?;
            }
            if p.layer == 0 {
                p.plp_type = r.try_get(1)? as u8;
                if p.plp_type == 1 {
                    p.num_subslices = r.try_get(14)? as u16;
                    p.subslice_interval = r.try_get(24)? as u32;
                }
                if (p.ti_mode == 1 || p.ti_mode == 2) && p.modulation == 0 {
                    p.ti_extended = r.try_get(1)? as u8;
                }
                if p.ti_mode == 1 {
                    p.cti_depth = r.try_get(3)? as u8;
                    p.cti_start_row = r.try_get(11)? as u16;
                } else if p.ti_mode == 2 {
                    p.hti_inter_subframe = r.try_get(1)? as u8;
                    p.hti_num_ti_blocks = r.try_get(4)? as u8 + 1;
                    p.hti_num_fec_blocks_max = r.try_get(12)? as u16;
                    if p.hti_inter_subframe == 0 {
                        p.hti_num_fec_blocks = r.try_get(12)? as u16;
                    } else {
                        for k in 0..p.hti_num_ti_blocks {
                            let n = r.try_get(12)? as u16;
                            if k == 0 {
                                p.hti_num_fec_blocks = n;
                            }
                        }
                    }
                    p.hti_cell_interleaver = r.try_get(1)? as u8;
                }
            } else {
                p.ldm_injection_level = r.try_get(5)? as u8;
            }
            f(L1dItem::Plp(&p));
        }
    }
    Some(r.try_get(16)? as u16)
}

/// The trailing `L1D_bsid` (any number of subframes, PLPs, bonding).
pub fn parse_bsid(msg: &[u8], l1b: &L1Basic) -> Option<u16> {
    walk_l1detail(msg, l1b, &mut |_| {})
}

/// Short names for logging.
pub fn fft_name(v: u8) -> &'static str {
    ["8K", "16K", "32K", "?"][v as usize & 3]
}

pub fn fec_name(v: u8) -> &'static str {
    match v {
        0 => "BCH+16K",
        1 => "BCH+64K",
        2 => "CRC+16K",
        3 => "CRC+64K",
        4 => "16K",
        5 => "64K",
        _ => "rsv",
    }
}

pub fn mod_name(v: u8) -> &'static str {
    match v {
        0 => "QPSK",
        1 => "16QAM",
        2 => "64QAM",
        3 => "256QAM",
        4 => "1024QAM",
        5 => "4096QAM",
        _ => "rsv",
    }
}

/// Code rate numerator over 15 (2..=13), or 0 if reserved.
pub fn cod_num(v: u8) -> u8 {
    if v <= 11 {
        v + 2
    } else {
        0
    }
}

pub fn ti_name(v: u8) -> &'static str {
    ["none", "CTI", "HTI", "rsv"][v as usize & 3]
}

/// Guard interval length in samples (0 if reserved).
pub fn gi_samples(v: u8) -> u16 {
    const T: [u16; 13] = [0, 192, 384, 512, 768, 1024, 1536, 2048, 2432, 3072, 3648, 4096, 4864];
    *T.get(v as usize).unwrap_or(&0)
}

/// Scattered pilot `(Dx, Dy)` (0, 0 if reserved).
pub fn sp_dx_dy(v: u8) -> (u8, u8) {
    const DX: [u8; 8] = [3, 4, 6, 8, 12, 16, 24, 32];
    if v >= 16 {
        return (0, 0);
    }
    (DX[(v >> 1) as usize], if v & 1 == 0 { 2 } else { 4 })
}
