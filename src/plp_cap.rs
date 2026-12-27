//! `AT+PLPCAP=<offset_us>`: one raw ADC window from inside a frame, for the
//! host data-PLP decoder (`tools/plp-host`).
//!
//! The L1 capture only reaches the preamble. Data PLPs sit anywhere in the
//! frame, so this takes two captures in the same frame:
//!
//! 1. A short one aimed at the bootstrap, as the L1 path does. The detector
//!    finds the symbol-0 CP start (`peak_index`).
//! 2. The long one, started `offset_us` after that CP start.
//!
//! Both start times are CYCCNT stamps, and the ADC runs off the same clock
//! (`SYS_CLOCK_HZ / WORK_RATE_HZ` cycles per work-rate sample), so the
//! bootstrap's position relative to the long window is exact to a sample
//! up to the fixed arm latency, which is the same for both captures.
//!
//! The dump is text on the log stream, ungated by `AT+LOG`:
//!
//! ```text
//! PLPCAP begin off_us=.. words=.. peak_rel=.. peak_rel_frac=.. ...
//! PLPSF/PLP/PLPTAB lines (the current L1-Detail table)
//! PLPCAP l1d <hex of the raw L1-Detail bits>
//! PLPCAP d <base64 of raw capture words, little-endian>   (many)
//! PLPCAP end words=.. fnv=..
//! ```
//!
//! `peak_rel` is the bootstrap symbol-0 CP start in work-rate samples
//! relative to word 0 of the dump (negative: it came before the window).

use crate::{adc_pio::AdcCapture, board, detect, l1dec, plp_log, timebase, usb_io};

/// Bootstrap capture: p0 lands ~9.4k samples in, partner ~3.6k later.
pub const BOOT_WORDS: usize = 16_384;

/// Cycles per work-rate sample (ADC = sysclk / 6, four ADC samples per word).
const CYC_PER_SAMPLE: u32 = board::SYS_CLOCK_HZ / board::WORK_RATE_HZ;

pub struct CapInfo {
    pub peak_rel: i64,
    pub words: usize,
}

/// Capture the bootstrap into `cap[len - BOOT_WORDS..]`, then the window
/// into `cap[..len - BOOT_WORDS]`. The caller has already waited until just
/// before the bootstrap. Returns `None` if the bootstrap was not found.
pub fn capture(
    adc: &mut AdcCapture,
    cap: &'static mut [u32],
    offset_us: u32,
    want_words: usize,
) -> Result<(&'static mut [u32], CapInfo), (&'static mut [u32], &'static str)> {
    let len = cap.len();
    let mut head_len = len - BOOT_WORDS;
    if want_words > 0 {
        head_len = head_len.min(want_words);
    }
    let base = cap.as_mut_ptr();
    // SAFETY: two disjoint halves of the same static buffer, rejoined below.
    let (head, tail) = unsafe {
        (
            core::slice::from_raw_parts_mut(base, head_len),
            core::slice::from_raw_parts_mut(base.add(len - BOOT_WORDS), BOOT_WORDS),
        )
    };
    let whole = || unsafe { core::slice::from_raw_parts_mut(base, len) };

    let (tail, cyc1) = adc.capture_stamped(tail);
    let det = detect::detect_bootstrap_words_locked(tail);
    if !det.detected {
        return Err((whole(), "no bootstrap"));
    }
    // CP start of the bootstrap, in CYCCNT.
    let cyc_boot = cyc1.wrapping_add(det.peak_index as u32 * CYC_PER_SAMPLE);
    let target = cyc_boot.wrapping_add(offset_us.wrapping_mul(board::SYS_CLOCK_HZ / 1_000_000));
    let now = timebase::cyccnt();
    // Too late (detect took longer than the offset): signed wrap compare.
    if (target.wrapping_sub(now) as i32) < 0 {
        return Err((whole(), "offset too small"));
    }
    while (target.wrapping_sub(timebase::cyccnt()) as i32) > 0 {
        core::hint::spin_loop();
    }
    let (_head, cyc2) = adc.capture_stamped(head);
    let dc = cyc2.wrapping_sub(cyc_boot) as i64;
    // peak_rel in samples, rounded to the nearest; fractional part is logged.
    let peak_rel = -((dc + (CYC_PER_SAMPLE as i64) / 2) / CYC_PER_SAMPLE as i64);
    let _ = tail;
    Ok((
        whole(),
        CapInfo {
            peak_rel,
            words: head_len,
        },
    ))
}

const B64: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/// Words per `PLPCAP d` line: 36 words = 144 bytes = 192 base64 chars.
const LINE_WORDS: usize = 36;

/// Stream the capture. Blocks for a few seconds while USB drains.
pub fn dump(
    words: &[u32],
    info: &CapInfo,
    offset_us: u32,
    cfo_hz: f32,
    rf_hz: u32,
    ps: u8,
    fec_mode: u8,
) -> bool {
    let mut l1d = [0u8; l1dec::L1D_RAW_BYTES];
    let snap = l1dec::l1d_raw_snapshot(&mut l1d);
    let (nbits, l1b) = match snap {
        Some((_, b, n)) => (n, Some(b)),
        None => (0, None),
    };
    if !drain(2_000) {
        return false;
    }
    usb_io::log_always_fmt(format_args!(
        "PLPCAP begin off_us={} words={} peak_rel={} cyc_per_sample={} work_hz={} cfo={} rf={} ps={}",
        offset_us,
        info.words,
        info.peak_rel,
        CYC_PER_SAMPLE,
        board::WORK_RATE_HZ,
        cfo_hz,
        rf_hz,
        ps,
    ));
    if let Some((fft, gi, dx, cells0)) = l1dec::preamble_geom(ps) {
        usb_io::log_always_fmt(format_args!(
            "PLPCAP pre ps={} fft={} gi={} dx={} cells0={}",
            ps, fft, gi, dx, cells0
        ));
    }
    if let Some(b) = l1b {
        let l1b_cells = if (1..=3).contains(&fec_mode) {
            l1dec::basic_cell_count(fec_mode)
        } else {
            0
        };
        usb_io::log_always_fmt(format_args!(
            "PLPCAP l1b l1b_fec={} l1b_cells={} l1d_cells={} l1d_fec={} pre_nsym={} pre_cred={} papr={} flm={} flen={} exs={} nsf={} {:?}",
            fec_mode,
            l1b_cells,
            b.l1_detail_total_cells,
            b.l1_detail_fec_type,
            b.preamble_num_symbols as u32 + 1,
            b.preamble_reduced_carriers,
            b.papr_reduction,
            b.frame_length_mode,
            b.frame_len_or_offset,
            b.excess_or_additional,
            b.num_subframes as u32 + 1,
            b.first_sub,
        ));
    }
    plp_log::print_current();
    if !drain(2_000) {
        return false;
    }
    // Raw L1-Detail bits, hex, in 96-char lines.
    if nbits > 0 {
        let nbytes = (nbits + 7) / 8;
        let mut line: heapless::String<256> = heapless::String::new();
        for (i, chunk) in l1d[..nbytes].chunks(48).enumerate() {
            line.clear();
            let _ = core::fmt::Write::write_fmt(
                &mut line,
                format_args!("PLPCAP l1d {} {} ", nbits, i * 48),
            );
            for b in chunk {
                let _ = core::fmt::Write::write_fmt(&mut line, format_args!("{:02x}", b));
            }
            usb_io::log_always(line.as_str());
        }
    }
    let mut h: u32 = 0x811c_9dc5;
    let mut line = [0u8; 12 + LINE_WORDS * 4 / 3 * 4 + 4];
    for chunk in words.chunks(LINE_WORDS) {
        if !drain(1_000) {
            usb_io::log_always("PLPCAP abort");
            return false;
        }
        line[..9].copy_from_slice(b"PLPCAP d ");
        let mut n = 9;
        let mut bytes = [0u8; LINE_WORDS * 4];
        for (i, w) in chunk.iter().enumerate() {
            bytes[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        let bytes = &bytes[..chunk.len() * 4];
        for &b in bytes {
            h = (h ^ b as u32).wrapping_mul(0x0100_0193);
        }
        for tri in bytes.chunks(3) {
            let b0 = tri[0] as u32;
            let b1 = *tri.get(1).unwrap_or(&0) as u32;
            let b2 = *tri.get(2).unwrap_or(&0) as u32;
            let v = (b0 << 16) | (b1 << 8) | b2;
            line[n] = B64[(v >> 18) as usize & 63];
            line[n + 1] = B64[(v >> 12) as usize & 63];
            line[n + 2] = if tri.len() > 1 { B64[(v >> 6) as usize & 63] } else { b'=' };
            line[n + 3] = if tri.len() > 2 { B64[v as usize & 63] } else { b'=' };
            n += 4;
        }
        // SAFETY: ASCII only.
        usb_io::log_always(unsafe { core::str::from_utf8_unchecked(&line[..n]) });
    }
    let _ = drain(1_000);
    usb_io::log_always_fmt(format_args!("PLPCAP end words={} fnv={:08x}", words.len(), h));
    let _ = drain(1_000);
    true
}

/// Pump USB until the log ring has room for another line, or `ms` passes.
fn drain(ms: u32) -> bool {
    let start = timebase::cyccnt();
    let lim = ms.saturating_mul(board::SYS_CLOCK_HZ / 1_000);
    loop {
        usb_io::service();
        if usb_io::log_pending() < 1_024 {
            return true;
        }
        if timebase::cyccnt().wrapping_sub(start) > lim {
            return false;
        }
    }
}
