//! `AT+PLP`: log the L1-Detail PLP table.
//!
//! Core 1 keeps the last good L1-Detail (see `l1dec::l1d_raw_snapshot`). With
//! `AT+PLP=1`, Core 0 walks it after each L1 OK and logs the table whenever
//! its content changes (time fields and per-frame FEC/CTI start excluded): one `PLPTAB` header, one
//! `PLPSF` line per subframe and one `PLP` line per PLP. `AT+PLP?` prints it
//! once on demand.

use core::fmt::Write;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::l1dec::l1d_table::{
    cod_num, fec_name, fft_name, gi_samples, mod_name, sp_dx_dy, ti_name, walk_l1detail, L1dItem,
    Packed, PlpInfo, SubframeInfo,
};
use crate::l1dec::{l1d_raw_snapshot, L1Basic, L1D_RAW_BYTES};
use crate::usb_io;

static ENABLED: AtomicBool = AtomicBool::new(false);
/// Hash of the last logged table (0: log the next one).
static LAST_HASH: AtomicU32 = AtomicU32::new(0);

pub fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

pub fn set_enabled(en: bool) {
    ENABLED.store(en, Ordering::Relaxed);
    LAST_HASH.store(0, Ordering::Relaxed);
}

/// FNV-1a over formatted text.
struct Fnv(u32);

impl Write for Fnv {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for b in s.bytes() {
            self.0 = (self.0 ^ b as u32).wrapping_mul(0x0100_0193);
        }
        Ok(())
    }
}

/// After each L1 OK: log the table if logging is on and it changed.
pub fn on_l1_ok() {
    if !enabled() {
        return;
    }
    let mut buf = [0u8; L1D_RAW_BYTES];
    let Some((_, l1b, bits)) = l1d_raw_snapshot(&mut buf) else {
        return;
    };
    let sig = Packed { bytes: &buf, n: bits };
    let mut h = Fnv(0x811c_9dc5);
    let bsid = walk_l1detail(&sig, &l1b, &mut |it| {
        let _ = match it {
            L1dItem::Subframe(sf) => write!(h, "{:?}", sf),
            // Where the frame starts in the FEC/CTI sequence moves every frame.
            L1dItem::Plp(p) => write!(
                h,
                "{:?}",
                PlpInfo { fec_block_start: 0, cti_start_row: 0, ..*p }
            ),
        };
    });
    let _ = write!(h, "{:?}{}{}", bsid, l1b.num_subframes, l1b.lls_flag);
    let hash = h.0 | 1;
    if LAST_HASH.swap(hash, Ordering::Relaxed) == hash {
        return;
    }
    print(&sig, &l1b, false);
}

/// `AT+PLP?` body, then the table (if any) on the log stream.
pub fn query(out: &mut heapless::String<64>) {
    let mut buf = [0u8; L1D_RAW_BYTES];
    let snap = l1d_raw_snapshot(&mut buf);
    let _ = write!(out, "+PLP: {},{}", u8::from(enabled()), u8::from(snap.is_some()));
    if let Some((_, l1b, bits)) = snap {
        print(&Packed { bytes: &buf, n: bits }, &l1b, true);
    }
}

/// Print the current table on the log stream (ungated), if there is one.
pub fn print_current() {
    let mut buf = [0u8; L1D_RAW_BYTES];
    if let Some((_, l1b, bits)) = l1d_raw_snapshot(&mut buf) {
        print(&Packed { bytes: &buf, n: bits }, &l1b, true);
    }
}

fn emit(line: &heapless::String<192>, always: bool) {
    if always {
        usb_io::log_always(line.as_str());
    } else {
        usb_io::log_write(line.as_str());
    }
}

fn print(sig: &Packed<'_>, l1b: &L1Basic, always: bool) {
    let mut n_plp = 0u32;
    let mut line: heapless::String<192> = heapless::String::new();
    let bsid = walk_l1detail(sig, l1b, &mut |it| {
        line.clear();
        match it {
            L1dItem::Subframe(sf) => fmt_subframe(&mut line, sf),
            L1dItem::Plp(p) => {
                n_plp += 1;
                fmt_plp(&mut line, p)
            }
        }
        emit(&line, always);
    });
    line.clear();
    let _ = write!(
        line,
        "PLPTAB bsid={} subframes={} plps={} lls={} tag={} l1d_bits={}{}",
        bsid.map(|b| b as i32).unwrap_or(-1),
        l1b.num_subframes as u32 + 1,
        n_plp,
        l1b.lls_flag,
        l1b.content_tag,
        sig.n,
        if bsid.is_none() { " TRUNCATED" } else { "" },
    );
    emit(&line, always);
}

fn fmt_subframe(w: &mut heapless::String<192>, sf: &SubframeInfo) {
    let p = &sf.params;
    let (dx, dy) = sp_dx_dy(p.sp_pattern);
    let _ = write!(
        w,
        "PLPSF {} fft={} gi={} nsym={} sp={}{}_{} boost={} cred={} sbs={}/{} null={} fi={} mux={} mimo={} miso={} plps={}",
        sf.index,
        fft_name(p.fft_size),
        gi_samples(p.guard_interval),
        p.num_ofdm_symbols,
        if p.mimo != 0 { "MP" } else { "SP" },
        dx,
        dy,
        p.sp_boost,
        p.reduced_carriers,
        p.sbs_first,
        p.sbs_last,
        sf.sbs_null_cells,
        sf.frequency_interleaver,
        sf.subframe_multiplex,
        p.mimo,
        p.miso,
        sf.num_plp,
    );
}

fn fmt_plp(w: &mut heapless::String<192>, p: &PlpInfo) {
    let _ = write!(
        w,
        "PLP sf={} id={} lls={} layer={} start={} size={} fec={} mod={} cod={}/15 scr={} ti={}",
        p.subframe,
        p.id,
        p.lls_flag,
        p.layer,
        p.start,
        p.size,
        fec_name(p.fec_type),
        mod_name(p.modulation),
        cod_num(p.code_rate),
        p.scrambler_type,
        ti_name(p.ti_mode),
    );
    let _ = match p.ti_mode {
        0 => write!(w, " fbs={}", p.fec_block_start),
        1 => write!(
            w,
            " depth={} row={} fbs={} ext={}",
            p.cti_depth, p.cti_start_row, p.fec_block_start, p.ti_extended
        ),
        2 => write!(
            w,
            " tib={} fecb={} fecmax={} ci={} isf={} ext={}",
            p.hti_num_ti_blocks,
            p.hti_num_fec_blocks,
            p.hti_num_fec_blocks_max,
            p.hti_cell_interleaver,
            p.hti_inter_subframe,
            p.ti_extended
        ),
        _ => Ok(()),
    };
    if p.layer != 0 {
        let _ = write!(w, " ldm={}", p.ldm_injection_level);
    } else if p.plp_type == 1 {
        let _ = write!(w, " disp={}x{}", p.num_subslices, p.subslice_interval);
    }
    if p.num_channel_bonded != 0 {
        let _ = write!(w, " bonded={}", p.num_channel_bonded);
    }
}
