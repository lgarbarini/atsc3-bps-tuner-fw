//! Host check of the L1-Detail walker (`src/l1dec/parse.rs`).
//!
//! Builds L1-Detail bit strings from field values (A/322 Table 9.8) and checks
//! the walk returns them.
//!
//!   cargo run --release --target x86_64-unknown-linux-gnu
#[allow(dead_code)]
#[path = "../../../src/l1dec/parse.rs"]
mod parse;

use parse::*;

struct W(Vec<u8>);
impl W {
    fn put(&mut self, n: u32, v: u64) {
        for i in (0..n).rev() {
            self.0.push(((v >> i) & 1) as u8);
        }
    }
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn bits(&mut self, n: u32) -> u64 {
        self.next() & ((1u64 << n) - 1)
    }
}

fn l1b(nsf: u8, tif: u8, first: SubframeParams) -> L1Basic {
    L1Basic {
        lls_flag: 1,
        time_info_flag: tif,
        papr_reduction: 0,
        num_subframes: nsf,
        preamble_num_symbols: 0,
        preamble_reduced_carriers: 0,
        l1_detail_size_bytes: 0,
        l1_detail_fec_type: 3,
        l1_detail_total_cells: 880,
        content_tag: 0,
        frame_length_mode: 1,
        frame_len_or_offset: 0,
        excess_or_additional: 0,
        first_sub: first,
    }
}

/// Serialize one PLP (layer 0 or LDM), no bonding, SISO.
fn put_plp(w: &mut W, p: &PlpInfo, num_rf: u8) {
    w.put(6, p.id as u64);
    w.put(1, p.lls_flag as u64);
    w.put(2, p.layer as u64);
    w.put(24, p.start as u64);
    w.put(24, p.size as u64);
    w.put(2, p.scrambler_type as u64);
    w.put(4, p.fec_type as u64);
    w.put(4, p.modulation as u64);
    w.put(4, p.code_rate as u64);
    w.put(2, p.ti_mode as u64);
    match p.ti_mode {
        0 => w.put(15, p.fec_block_start as u64),
        1 => w.put(22, p.fec_block_start as u64),
        _ => {}
    }
    if num_rf > 0 {
        w.put(3, 0);
    }
    if p.layer == 0 {
        w.put(1, p.plp_type as u64);
        if p.plp_type == 1 {
            w.put(14, p.num_subslices as u64);
            w.put(24, p.subslice_interval as u64);
        }
        if (p.ti_mode == 1 || p.ti_mode == 2) && p.modulation == 0 {
            w.put(1, p.ti_extended as u64);
        }
        if p.ti_mode == 1 {
            w.put(3, p.cti_depth as u64);
            w.put(11, p.cti_start_row as u64);
        } else if p.ti_mode == 2 {
            w.put(1, 0);
            w.put(4, p.hti_num_ti_blocks as u64 - 1);
            w.put(12, p.hti_num_fec_blocks_max as u64);
            w.put(12, p.hti_num_fec_blocks as u64);
            w.put(1, p.hti_cell_interleaver as u64);
        }
    } else {
        w.put(5, p.ldm_injection_level as u64);
    }
}

fn collect(sig: &[u8], b: &L1Basic) -> (Option<u16>, Vec<SubframeInfo>, Vec<PlpInfo>) {
    let (mut sfs, mut plps) = (vec![], vec![]);
    let bsid = walk_l1detail(sig, b, &mut |it| match it {
        L1dItem::Subframe(s) => sfs.push(*s),
        L1dItem::Plp(p) => plps.push(*p),
    });
    (bsid, sfs, plps)
}

/// The DC capture (BSID 540): 8K subframe with PLPs 0 and 16, 16K subframe with PLP 1.
fn dc_capture() {
    let sf0 = SubframeParams {
        fft_size: 0,
        guard_interval: 6,
        num_ofdm_symbols: 35,
        sp_pattern: 1,
        sp_boost: 4,
        sbs_last: 1,
        ..Default::default()
    };
    let sf1 = SubframeParams {
        fft_size: 1,
        guard_interval: 6,
        num_ofdm_symbols: 75,
        sp_pattern: 4,
        sp_boost: 4,
        sbs_first: 1,
        ..Default::default()
    };
    let b = l1b(1, 3, sf0);
    let plp0 = PlpInfo {
        subframe: 0, id: 0, lls_flag: 1, start: 0, size: 199_800, fec_type: 0, modulation: 2,
        code_rate: 9, ti_mode: 2, hti_num_ti_blocks: 2, hti_num_fec_blocks_max: 74,
        hti_num_fec_blocks: 74, hti_cell_interleaver: 0, ..Default::default()
    };
    let plp16 = PlpInfo {
        subframe: 0, id: 16, start: 199_800, size: 8_100, fec_type: 0, modulation: 0,
        code_rate: 0, ti_mode: 2, hti_num_ti_blocks: 1, hti_num_fec_blocks_max: 1,
        hti_num_fec_blocks: 1, ti_extended: 0, ..Default::default()
    };
    let plp1 = PlpInfo {
        subframe: 1, id: 1, start: 0, size: 600_000, fec_type: 1, modulation: 3, code_rate: 9,
        ti_mode: 2, hti_num_ti_blocks: 1, hti_num_fec_blocks_max: 40, hti_num_fec_blocks: 40,
        ..Default::default()
    };
    let mut w = W(vec![]);
    w.put(4, 1);
    w.put(3, 0);
    w.put(32, 1_775_341_423);
    w.put(10, 830);
    w.put(10, 954);
    w.put(10, 830);
    // subframe 0
    w.put(1, 0); // multiplex
    w.put(1, 1); // frequency interleaver
    w.put(13, 77); // sbs null cells
    w.put(6, 1);
    put_plp(&mut w, &plp0, 0);
    put_plp(&mut w, &plp16, 0);
    // subframe 1
    w.put(1, sf1.mimo as u64);
    w.put(2, sf1.miso as u64);
    w.put(2, sf1.fft_size as u64);
    w.put(3, sf1.reduced_carriers as u64);
    w.put(4, sf1.guard_interval as u64);
    w.put(11, sf1.num_ofdm_symbols as u64 - 1);
    w.put(5, sf1.sp_pattern as u64);
    w.put(3, sf1.sp_boost as u64);
    w.put(1, sf1.sbs_first as u64);
    w.put(1, sf1.sbs_last as u64);
    w.put(1, 0);
    w.put(1, 1);
    w.put(13, 55);
    w.put(6, 0);
    put_plp(&mut w, &plp1, 0);
    w.put(16, 540);
    w.put(5, 0); // reserved padding

    let (bsid, sfs, plps) = collect(&w.0, &b);
    assert_eq!(bsid, Some(540));
    assert_eq!(sfs.len(), 2);
    assert_eq!(sfs[0].params, sf0);
    assert_eq!(sfs[0].sbs_null_cells, 77);
    assert_eq!(sfs[1].params, sf1);
    assert_eq!(sfs[1].sbs_null_cells, 55);
    assert_eq!(plps, vec![plp0, plp16, plp1]);
    assert_eq!(parse_bsid(&w.0, &b), Some(540));

    // Same bits packed MSB-first.
    let mut bytes = vec![0u8; (w.0.len() + 7) / 8];
    for (i, &bit) in w.0.iter().enumerate() {
        bytes[i / 8] |= bit << (7 - i % 8);
    }
    let packed = Packed { bytes: &bytes, n: w.0.len() };
    let mut n = 0;
    assert_eq!(walk_l1detail(&packed, &b, &mut |_| n += 1), Some(540));
    assert_eq!(n, 5);

    // Truncation anywhere before the BSID ends in None, never a panic.
    let full = w.0.len() - 5;
    for cut in 0..full {
        assert_eq!(parse_bsid(&w.0[..cut], &b), None, "cut {cut}");
    }
    println!("dc capture: ok ({} bits)", full);
}

/// Random single-subframe, unbonded, SISO tables reach the right BSID.
/// (Checked once against the pre-walker single-subframe parser: identical.)
fn cross_check() {
    let mut r = Rng(0x9E37_79B9_7F4A_7C15);
    for _ in 0..20_000 {
        let tif = r.bits(2) as u8;
        let sbs = r.bits(2) as u8;
        let mut w = W(vec![]);
        w.put(4, 1);
        w.put(3, 0);
        let tbits = [0, 42, 52, 62][tif as usize];
        w.put(tbits, r.bits(tbits.max(1)) & if tbits == 0 { 0 } else { u64::MAX });
        w.put(1, r.bits(1));
        if sbs != 0 {
            w.put(13, r.bits(13));
        }
        let nplp = r.bits(3);
        w.put(6, nplp);
        for _ in 0..=nplp {
            let ti = r.bits(2) % 3;
            let p = PlpInfo {
                id: r.bits(6) as u8,
                lls_flag: r.bits(1) as u8,
                layer: (r.bits(2) % 2) as u8,
                start: r.bits(24) as u32,
                size: r.bits(24) as u32,
                fec_type: (r.bits(3) % 6) as u8,
                modulation: (r.bits(3) % 4) as u8,
                code_rate: (r.bits(4) % 12) as u8,
                ti_mode: ti as u8,
                fec_block_start: r.bits(if ti == 1 { 22 } else { 15 }) as u32,
                plp_type: r.bits(1) as u8,
                num_subslices: r.bits(14) as u16,
                subslice_interval: r.bits(24) as u32,
                cti_depth: r.bits(3) as u8,
                cti_start_row: r.bits(11) as u16,
                hti_num_ti_blocks: r.bits(4) as u8 + 1,
                hti_num_fec_blocks_max: r.bits(12) as u16,
                hti_num_fec_blocks: r.bits(12) as u16,
                ldm_injection_level: r.bits(5) as u8,
                ..Default::default()
            };
            put_plp(&mut w, &p, 0);
        }
        let bsid = r.bits(16) as u16;
        w.put(16, bsid as u64);
        let first = SubframeParams { sbs_first: sbs & 1, sbs_last: sbs >> 1, ..Default::default() };
        let b = l1b(0, tif, first);
        assert_eq!(parse_bsid(&w.0, &b), Some(bsid));
    }
    println!("random single-subframe: 20000 ok");
}

fn main() {
    assert_eq!(sp_dx_dy(1), (3, 4));
    assert_eq!(sp_dx_dy(4), (6, 2));
    assert_eq!(gi_samples(6), 1536);
    dc_capture();
    cross_check();
}
