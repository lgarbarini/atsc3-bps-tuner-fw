//! Feature `psram-tables`: APS6404L on QMI window 1, then a copy of `.flash_tables`.
//!
//! GPIO19 must already be `FunctionXipCs1` with the pad pulldown off. Direct-mode
//! register writes run from a copy of `.sram_boot_src` on striped SRAM
//! (`l1_ipc::CAP_L1`, not yet captured). `DIRECT_CSR.EN` turns a flash
//! fetch into a bus fault, so that copy has no calls out of itself. `install`
//! runs before Core 1 is spawned and wipes the copy before returning. CS0 is
//! never asserted. Window 0 (the W25Q) is not rewritten.
//!
//! The copy destination is the uncached mirror (`0x15000000`). A cached write can
//! sit in the XIP cache and never reach the chip. After the copy, the table lines
//! are invalidated so later cached reads at `0x11000000` fill from PSRAM.

use core::arch::asm;

use defmt::{error, info};

const PSRAM_CACHED: usize = 0x1100_0000;
const PSRAM_UNCACHED_DELTA: usize = 0x0400_0000;
const XIP_BASE: usize = 0x1000_0000;
/// Cache-maintenance window. Low 3 bits of the address are the operation.
const XIP_MAINT: usize = 0x1800_0000;
const OP_INVALIDATE_ADDR: usize = 2;
const CACHE_LINE: usize = 8;

const PSRAM_KGD: u8 = 0x5D;

const QMI_CSR: *mut u32 = 0x400d_0000 as *mut u32;
const CSR_EN: u32 = 1 << 0;
const CSR_BUSY: u32 = 1 << 1;
const CSR_CS0: u32 = 1 << 2;
const CSR_CS1: u32 = 1 << 3;
const CSR_TXEMPTY: u32 = 1 << 11;
const TX_QUAD_OE: u32 = (2 << 16) | (1 << 19);

unsafe extern "C" {
    static __flash_tables_start: u8;
    static __flash_tables_end: u8;
    static __sram_text_start: u8;
    static __sram_text_end: u8;
    static __sram_text_load: u8;
    static __sram_boot_src_start: u8;
    static __sram_boot_src_end: u8;
    static _stack_start: u8;
    static _stack_end: u8;
}

/// Copy `n` bytes from a flash load address into SRAM. `n` is a byte count,
/// not an end pointer: the load address and the destination are in different
/// regions, so subtracting them wraps and the copy runs off the end of SRAM.
unsafe fn copy_sram(load: *const u8, dst: *mut u8, n: usize) {
    let mut i = 0usize;
    while i < n {
        (dst.add(i) as *mut u32).write_volatile((load.add(i) as *const u32).read());
        i += 4;
    }
    asm!("dsb");
    asm!("isb");
}

struct BootFns {
    enter_quad: unsafe fn(*mut u8) -> u32,
    program_m1: unsafe fn(u32),
    wipe: *mut u8,
    wipe_n: usize,
}

/// Copy the QMI direct-mode blob onto `dst_buf` (striped SRAM) and return
/// pointers into that copy. The blob is position-independent: no calls leave it.
///
/// `None` if the image is missing, not 4-byte aligned, or bigger than the
/// buffer. An erased load image is `0xFF`; jumping at it is a HardFault.
unsafe fn place_boot_code(dst_buf: &mut [u32]) -> Option<BootFns> {
    let src = core::ptr::addr_of!(__sram_boot_src_start);
    let end = core::ptr::addr_of!(__sram_boot_src_end);
    let n = (end as usize).wrapping_sub(src as usize);
    if n == 0 || n % 4 != 0 || n > 0x1000 {
        return None;
    }
    let base_addr = dst_buf.as_mut_ptr() as usize;
    let buf_end = base_addr.saturating_add(dst_buf.len().saturating_mul(4));
    let dst_addr = base_addr.wrapping_add(15) & !15;
    if dst_addr.saturating_add(n) > buf_end {
        return None;
    }
    if (src as *const u32).read_volatile() == 0xffff_ffff {
        return None;
    }
    let dst = dst_addr as *mut u8;
    copy_sram(src, dst, n);
    let base = src as usize;
    let enter_off = (psram_enter_quad as *const () as usize & !1).wrapping_sub(base);
    let prog_off = (program_m1 as *const () as usize & !1).wrapping_sub(base);
    if enter_off >= n || prog_off >= n {
        return None;
    }
    let enter_quad = core::mem::transmute::<usize, unsafe fn(*mut u8) -> u32>(
        dst_addr.wrapping_add(enter_off) | 1,
    );
    let program_m1 =
        core::mem::transmute::<usize, unsafe fn(u32)>(dst_addr.wrapping_add(prog_off) | 1);
    Some(BootFns {
        enter_quad,
        program_m1,
        wipe: dst,
        wipe_n: n,
    })
}

/// Enter quad mode, program window 1, copy the flash table bank into PSRAM.
///
/// Halts the caller's job on failure: the linker has already pointed every
/// table reference at PSRAM, so falling back to flash is not possible.
pub fn install() -> Result<(), &'static str> {
    // Flash XIP still works here. Direct mode is not on yet, so this copy
    // must finish before `psram_enter_quad`. The load address is in the
    // contiguous app image; erased flash reads as 0xFF.
    let text_load = core::ptr::addr_of!(__sram_text_load);
    let text_start = core::ptr::addr_of!(__sram_text_start) as *mut u8;
    let text_n = (core::ptr::addr_of!(__sram_text_end) as usize).wrapping_sub(text_start as usize);
    // SRAM89_CODE is 0xB00. A wrapped length here is the same fault as a wild copy.
    if text_n == 0 || text_n % 4 != 0 || text_n > 0xB00 {
        return Err("psram text");
    }
    if unsafe { (text_load as *const u32).read_volatile() } == 0xffff_ffff {
        return Err("psram text");
    }
    unsafe {
        copy_sram(text_load, text_start, text_n);
    }
    // CAP_L1 is still the zeroed capture buffer. Core 1 is not running.
    let Some(scratch) = crate::l1_ipc::cap_l1_mut() else {
        return Err("psram scratch");
    };
    let Some(boot) = (unsafe { place_boot_code(scratch) }) else {
        return Err("psram boot");
    };

    let vma = core::ptr::addr_of!(__flash_tables_start) as usize;
    let end = core::ptr::addr_of!(__flash_tables_end) as usize;
    // Only occupant of both regions: load address is the flash-bank origin
    // plus the same offset as the PSRAM VMA (0 with the current script).
    const FLASH_TABLES: usize = 0x1010_0000;
    let lma = FLASH_TABLES + vma.wrapping_sub(PSRAM_CACHED);
    let len = end.wrapping_sub(vma);
    if len == 0 || end < vma {
        return Err("tables empty");
    }
    // Sentinel is one word past the image.
    if vma < PSRAM_CACHED
        || vma.wrapping_add(len).saturating_add(4) > PSRAM_CACHED + 8 * 1024 * 1024
    {
        return Err("tables vma");
    }
    if len % 4 != 0 || vma % CACHE_LINE != 0 || lma % 4 != 0 {
        return Err("tables align");
    }

    let qmi = unsafe { &*rp235x_hal::pac::QMI::ptr() };
    let m0_before = qmi.m0_timing().read().bits();

    let init_timing = if crate::board::SYS_CLOCK_HZ > 200_000_000 {
        m1_timing_word_div(2, 6)
    } else {
        m1_timing_word(1)
    };
    let mut id = [0u8; 7];
    // `free` restores PRIMASK. `enable()` would turn IRQs on if main had not yet.
    let rc = cortex_m::interrupt::free(|_| unsafe {
        let rc = (boot.enter_quad)(id.as_mut_ptr());
        if rc == 0 {
            // Boot with clkdiv=6 at 300 MHz until rxdelay calibration completes.
            (boot.program_m1)(init_timing);
        }
        rc
    });

    // Sweep rxdelay 0..=7 across clkdiv [3, 4, 6] and select the widest passing eye center.
    let mut final_m1_timing = init_timing;
    if rc == 0 && crate::board::SYS_CLOCK_HZ > 200_000_000 {
        const CAL_WORDS: usize = 64;
        let cal_pat = |i: usize| -> u32 {
            0xA55A_3CC3u32
                ^ ((i as u32).wrapping_mul(0x9E37_79B9))
                ^ if i & 1 == 0 { 0x0F0F_F0F0 } else { 0xF0F0_0F0F }
        };
        let cal_dst = (vma + PSRAM_UNCACHED_DELTA) as *mut u32;
        let cal_cached = vma as *const u32;
        for i in 0..CAL_WORDS {
            unsafe { cal_dst.add(i).write_volatile(cal_pat(i)) };
        }
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
        unsafe { asm!("dsb") };

        let mut picked = None;
        for &clkdiv in &[3u32, 4u32, 6u32] {
            let mut pass_mask = 0u8;
            for rx in 0u32..8 {
                let timing = m1_timing_word_div(rx, clkdiv);
                cortex_m::interrupt::free(|_| unsafe {
                    (boot.program_m1)(timing);
                });
                invalidate_lines(vma - XIP_BASE, CAL_WORDS * 4);
                let mut ok = true;
                for i in 0..CAL_WORDS {
                    let got = unsafe { cal_cached.add(i).read_volatile() };
                    if got != cal_pat(i) {
                        ok = false;
                        break;
                    }
                }
                if ok {
                    pass_mask |= 1u8 << rx;
                }
            }
            if let Some(best_rx) = widest_run_center(pass_mask) {
                let timing = m1_timing_word_div(best_rx, clkdiv);
                cortex_m::interrupt::free(|_| unsafe {
                    (boot.program_m1)(timing);
                });
                picked = Some(timing);
                break;
            }
        }
        if let Some(t) = picked {
            final_m1_timing = t;
        }
    }

    // Capture will reuse this buffer. Drop the executable copy first.
    unsafe {
        core::ptr::write_bytes(boot.wipe, 0, boot.wipe_n);
        asm!("dsb");
        asm!("isb");
    }

    if rc == 2 {
        return Err("psram timeout");
    }
    if rc != 0 {
        error!(
            "psram id {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x}",
            id[0], id[1], id[2], id[3], id[4], id[5], id[6]
        );
        return Err("psram id");
    }
    let m0_after = qmi.m0_timing().read().bits();
    if m0_after != m0_before {
        error!("psram m0 {:08x} -> {:08x}", m0_before, m0_after);
        return Err("psram m0");
    }

    let src = lma as *const u32;
    let n = len / 4;
    // Erased bank is what an app-only flash leaves at 0x10100000.
    let head = unsafe { src.read() };
    if head == 0xffff_ffff && unsafe { src.add(1).read() } == 0xffff_ffff {
        return Err("tables erased");
    }

    let dst = (vma + PSRAM_UNCACHED_DELTA) as *mut u32;
    let t0 = cortex_m::peripheral::DWT::cycle_count();
    let mut i = 0;
    while i < n {
        unsafe {
            dst.add(i).write_volatile(src.add(i).read());
        }
        i += 1;
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
    unsafe { asm!("dsb") };

    // One word past the image, uncached, so a window that aliases flash cannot pass.
    const SENTINEL: u32 = 0xA5A5_5A5A;
    unsafe {
        dst.add(n).write_volatile(SENTINEL);
        asm!("dsb");
        let got = dst.add(n).read_volatile();
        dst.add(n).write_volatile(0);
        asm!("dsb");
        if got != SENTINEL {
            error!("psram sentinel got {:08x}", got);
            return Err("psram sentinel");
        }
    }

    invalidate_lines(vma - XIP_BASE, len + 4);
    // Reads only from here. A later store must not allocate a dirty line.
    qmi_clear_writable_m1();
    let copy_cycles = cortex_m::peripheral::DWT::cycle_count().wrapping_sub(t0);

    let cached = vma as *const u32;
    i = 0;
    while i < n {
        let want = unsafe { src.add(i).read() };
        let got = unsafe { cached.add(i).read_volatile() };
        if want != got {
            error!(
                "psram mismatch @{=usize} want={:08x} got={:08x}",
                i * 4,
                want,
                got
            );
            return Err("psram mismatch");
        }
        i += 1;
    }

    let check_cycles = cortex_m::peripheral::DWT::cycle_count().wrapping_sub(t0) - copy_cycles;
    let hz_per_ms = crate::board::SYS_CLOCK_HZ / 1000;
    let main_stack =
        core::ptr::addr_of!(_stack_start) as usize - core::ptr::addr_of!(_stack_end) as usize;
    info!(
        "psram tables {=usize} bytes copy {=u32} ms check {=u32} ms m0={:08x} m1={:08x} kgd @{=u8} core0_stk={=usize}",
        len,
        copy_cycles / hz_per_ms,
        check_cycles / hz_per_ms,
        m0_before,
        final_m1_timing,
        id.iter().position(|&b| b == PSRAM_KGD).unwrap_or(0xff) as u8,
        main_stack
    );
    Ok(())
}

fn qmi_clear_writable_m1() {
    let xip = unsafe { &*rp235x_hal::pac::XIP_CTRL::ptr() };
    xip.ctrl().modify(|_, w| w.writable_m1().clear_bit());
    unsafe { asm!("dsb") };
}

fn invalidate_lines(offset: usize, len: usize) {
    let start = offset & !(CACHE_LINE - 1);
    let end = (offset + len + CACHE_LINE - 1) & !(CACHE_LINE - 1);
    let mut off = start;
    while off < end {
        unsafe {
            ((XIP_MAINT + off + OP_INVALIDATE_ADDR) as *mut u8).write_volatile(0);
        }
        off += CACHE_LINE;
    }
    unsafe {
        asm!("dsb");
        asm!("isb");
    }
}

/// Pick the center bit index of the longest contiguous run of 1-bits in `mask`.
#[cfg_attr(not(feature = "sysclk-300"), allow(dead_code))]
fn widest_run_center(mask: u8) -> Option<u32> {
    let mut best_start = 0u32;
    let mut best_len = 0u32;
    let mut cur_start = 0u32;
    let mut cur_len = 0u32;
    for bit in 0u32..8 {
        if (mask & (1u8 << bit)) != 0 {
            if cur_len == 0 {
                cur_start = bit;
            }
            cur_len += 1;
            if cur_len > best_len {
                best_len = cur_len;
                best_start = cur_start;
            }
        } else {
            cur_len = 0;
        }
    }
    if best_len == 0 {
        None
    } else {
        Some(best_start + best_len / 2)
    }
}

/// Quad read `EB`, 24 dummy bits. Quad write `38`. Scales all timing fields to
/// `SYS_CLOCK_HZ` so APS6404L `tCPH` (≥50 ns) and `tCEM` (≤8 µs) hold at both
/// 150 MHz (`clkdiv=2` → 75 MHz) and 300 MHz (`clkdiv=3` → 100 MHz).
fn m1_timing_word(rxdelay: u32) -> u32 {
    let clkdiv = ((crate::board::SYS_CLOCK_HZ + 109_000_000 - 1) / 109_000_000).max(2);
    m1_timing_word_div(rxdelay, clkdiv)
}

fn m1_timing_word_div(rxdelay: u32, clkdiv: u32) -> u32 {
    let sys = crate::board::SYS_CLOCK_HZ as u64;
    const MAX_SELECT_FS64: u64 = 125_000_000;
    const MIN_DESELECT_FS: u64 = 53_000_000;
    let fs = 1_000_000_000_000_000u64 / sys;
    let max_select = ((MAX_SELECT_FS64 / fs) as u32).min(63);
    let min_deselect = (((MIN_DESELECT_FS + fs - 1) / fs) as u32).min(31);
    let sel_setup = if crate::board::SYS_CLOCK_HZ > 200_000_000 { 1u32 } else { 0u32 };
    (clkdiv & 0xff)
        | ((rxdelay & 0x7) << 8)
        | (min_deselect << 12)
        | (max_select << 17)
        | (3 << 23)
        | (sel_setup << 25)
        | (2 << 28)
        | (1 << 30)
}

/// Exit quad if a previous boot left the part there, read the id, and on
/// KGD `0x5D` reset and enter quad.
///
/// Returns 0 on quad mode, 1 if KGD was missing, 2 on a direct-mode timeout.
/// Clears `DIRECT_CSR.EN` before returning.
#[link_section = ".sram_boot_src"]
#[inline(never)]
unsafe fn psram_enter_quad(id: *mut u8) -> u32 {
    const DIRECT_CLKDIV: u32 = if crate::board::SYS_CLOCK_HZ > 200_000_000 { 60 } else { 30 };
    const RESET_NOPS: u32 = if crate::board::SYS_CLOCK_HZ > 200_000_000 { 16_000 } else { 8_000 };
    let csr = QMI_CSR;
    let tx = QMI_CSR.add(1);
    let rx = QMI_CSR.add(2);
    let mut spin = 2_000_000u32;

    csr.write_volatile((DIRECT_CLKDIV << 22) | CSR_EN);
    let rc = 'run: {
        if !wait_busy(csr, &mut spin) {
            break 'run 2;
        }
        if !cs1_byte(csr, tx, rx, &mut spin, TX_QUAD_OE | 0xF5) {
            break 'run 2;
        }
        cs_gap();
        csr.write_volatile((csr.read_volatile() | CSR_CS1) & !CSR_CS0);
        let mut i = 0u32;
        while i < 7 {
            let cmd = if i == 0 { 0x9Fu32 } else { 0xFFu32 };
            tx.write_volatile(cmd);
            if !wait_txempty(csr, &mut spin) || !wait_busy(csr, &mut spin) {
                break 'run 2;
            }
            id.add(i as usize)
                .write_volatile((rx.read_volatile() & 0xff) as u8);
            i += 1;
        }
        csr.write_volatile(csr.read_volatile() & !(CSR_CS0 | CSR_CS1));
        cs_gap();

        let mut found = false;
        let mut k = 0u32;
        while k < 7 {
            if id.add(k as usize).read_volatile() == PSRAM_KGD {
                found = true;
                break;
            }
            k += 1;
        }
        if !found {
            break 'run 1;
        }
        if !cs1_byte(csr, tx, rx, &mut spin, 0x66) {
            break 'run 2;
        }
        cs_gap();
        if !cs1_byte(csr, tx, rx, &mut spin, 0x99) {
            break 'run 2;
        }
        let mut d = 0u32;
        while d < RESET_NOPS {
            asm!("nop");
            d += 1;
        }
        if !cs1_byte(csr, tx, rx, &mut spin, 0x35) {
            break 'run 2;
        }
        cs_gap();
        0
    };
    csr.write_volatile(csr.read_volatile() & !(CSR_EN | CSR_CS0 | CSR_CS1));
    let mut n = 0u32;
    while n < 64 {
        if csr.read_volatile() & CSR_BUSY == 0 {
            break;
        }
        n += 1;
    }
    asm!("dsb");
    rc
}

/// Program QMI window 1 and allow writes through it. Must run from SRAM.
#[link_section = ".sram_boot_src"]
#[inline(never)]
unsafe fn program_m1(timing: u32) {
    let qmi = 0x400d_0000 as *mut u32;
    let xip = 0x400c_8000 as *mut u32;
    let mut n = 0u32;
    while n < 1000 {
        if qmi.read_volatile() & CSR_BUSY == 0 {
            break;
        }
        n += 1;
    }
    // Built with shifts so the literal pool cannot land in flash. A flash
    // fetch in between these stores makes QMI ignore the window-1 write.
    let q = 2u32;
    let rfmt = q | (q << 2) | (q << 4) | (q << 6) | (q << 8) | (1 << 12) | (6 << 16);
    let wfmt = q | (q << 2) | (q << 4) | (q << 6) | (q << 8) | (1 << 12);
    qmi.add(8).write_volatile(timing);
    qmi.add(9).write_volatile(rfmt);
    qmi.add(10).write_volatile(0xeb);
    qmi.add(11).write_volatile(wfmt);
    qmi.add(12).write_volatile(0x38);
    let ctrl = xip.read_volatile();
    // Bit 11 is WRITABLE_M1. Do not set bit 10 (WRITABLE_M0).
    xip.write_volatile(ctrl | (1 << 11));
    asm!("dsb");
}

#[link_section = ".sram_boot_src"]
#[inline(always)]
unsafe fn wait_busy(csr: *mut u32, spin: &mut u32) -> bool {
    loop {
        if csr.read_volatile() & CSR_BUSY == 0 {
            return true;
        }
        *spin -= 1;
        if *spin == 0 {
            return false;
        }
    }
}

#[link_section = ".sram_boot_src"]
#[inline(always)]
unsafe fn wait_txempty(csr: *mut u32, spin: &mut u32) -> bool {
    loop {
        if csr.read_volatile() & CSR_TXEMPTY != 0 {
            return true;
        }
        *spin -= 1;
        if *spin == 0 {
            return false;
        }
    }
}

#[link_section = ".sram_boot_src"]
#[inline(always)]
unsafe fn cs1_byte(csr: *mut u32, tx: *mut u32, rx: *mut u32, spin: &mut u32, word: u32) -> bool {
    csr.write_volatile((csr.read_volatile() | CSR_CS1) & !CSR_CS0);
    tx.write_volatile(word);
    if !wait_busy(csr, spin) {
        return false;
    }
    let _ = rx.read_volatile();
    csr.write_volatile(csr.read_volatile() & !(CSR_CS0 | CSR_CS1));
    true
}

#[link_section = ".sram_boot_src"]
#[inline(always)]
fn cs_gap() {
    const CS_GAP_NOPS: u32 = if crate::board::SYS_CLOCK_HZ > 200_000_000 { 128 } else { 64 };
    let mut d = 0u32;
    while d < CS_GAP_NOPS {
        unsafe { asm!("nop") };
        d += 1;
    }
}
