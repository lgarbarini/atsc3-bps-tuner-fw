//! One-way RP2350 OTP program so BOOTSEL accepts the Fab2 24 MHz TCXO.
//!
//! Stock `picotool` talks to the USB bootloader. That bootloader assumes a
//! 12 MHz crystal until these rows are set, so it cannot be used to program
//! them. Flash this image over SWD (`cargo run --release --bin usb-bringup`).
//! It is not the day-to-day `bringup` image, and `cargo run` without
//! `--bin usb-bringup` does not burn OTP.
//!
//! Rows (pico-sdk `otp_data.h`), in order:
//!
//! * `BOOTSEL_PLL_CFG` row `0x57`, ECC. 24 MHz / 1 × 50 / (5 × 5) = 48 MHz,
//!   VCO 1200 MHz. Same divisors as the runtime USB PLL.
//! * `BOOTSEL_XOSC_CFG` row `0x58`, ECC. `FREQ_RANGE` 10–30 MHz, startup
//!   count for 1 ms at 24 MHz.
//! * `BOOT_FLAGS0` rows `0x48`, `0x49`, `0x4a` (RBIT-3). Set only bit 2,
//!   `ENABLE_BOOTSEL_NON_DEFAULT_PLL_XOSC_CFG`, and only after both ECC rows
//!   read back. Two of the three copies make the bit live.
//!
//! A row that is already the target is left alone. A row that is neither
//! blank nor the target stops the program before the enable bit is set.
//! Nothing else in OTP is written: no debug disable, no flash-boot disable,
//! no secure boot. The flag write is the row's existing bits with bit 2
//! set, so other bits already burned in that copy are not presented as
//! clears (`BOOTROM_ERROR_UNSUPPORTED_MODIFICATION`, -18, writes nothing).
//! After the reads are logged, and before the first write, RTT counts down
//! 3 seconds. Reset during that count leaves OTP unchanged.
//! `clk_ref` is the 24 MHz XOSC (the OTP block requires `clk_ref` ≤ 25 MHz).
//! The PLL is not started. The image halts; it does not reboot into BOOTSEL.

#![no_std]
#![no_main]

use defmt::{error, info};
use defmt_rtt as _;
use panic_probe as _;

use embedded_hal::digital::OutputPin;
use rp235x_hal as hal;

use hal::gpio::OutputDriveStrength;
use hal::Sio;

/// Y3 TCXO. CMOS into XIN, XOUT open.
const XOSC_HZ: u32 = 24_000_000;
/// SDK 1 ms startup count: `((Hz/kHz + 128) / 256)`.
const XOSC_STARTUP: u16 = (((XOSC_HZ / 1_000) + 128) / 256) as u16;

/// `BOOTSEL_PLL_CFG` row. ECC, 16-bit payload.
const ROW_PLL: u16 = 0x0057;
/// `BOOTSEL_XOSC_CFG` row. ECC, 16-bit payload.
const ROW_XOSC: u16 = 0x0058;
/// `BOOT_FLAGS0` and its two RBIT-3 copies.
const ROW_FLAGS: [u16; 3] = [0x0048, 0x0049, 0x004a];
/// `ENABLE_BOOTSEL_NON_DEFAULT_PLL_XOSC_CFG`, bit 2 of each raw copy.
const FLAG_PLL_XOSC: u32 = 1 << 2;

/// `rom otp_access` row_and_flags. Bits 15:0 row, bit 16 write, bit 17 ECC.
const OTP_CMD_WRITE: u32 = 0x0001_0000;
const OTP_CMD_ECC: u32 = 0x0002_0000;

/// FBDIV 50, POSTDIV1 5, POSTDIV2 5, REFDIV field 0 (divisor 1).
/// `(24 MHz / 1) × 50 / (5 × 5) = 48 MHz`, VCO 1200 MHz.
const PLL_CFG: u16 = {
    let fbdiv: u16 = 50;
    let postdiv1: u16 = 5;
    let postdiv2: u16 = 5;
    let refdiv_m1: u16 = 0;
    assert!(fbdiv >= 16 && fbdiv <= 320);
    assert!(postdiv1 >= 1 && postdiv1 <= 7);
    assert!(postdiv2 >= 1 && postdiv2 <= 7);
    assert!(refdiv_m1 <= 1);
    assert!((24_000_000u32 / 1) * (fbdiv as u32) / ((postdiv1 as u32) * (postdiv2 as u32)) == 48_000_000);
    assert!((24_000_000u32 / 1) * (fbdiv as u32) == 1_200_000_000);
    fbdiv | (postdiv1 << 9) | (postdiv2 << 12) | (refdiv_m1 << 15)
};

/// STARTUP in bits 13:0, RANGE = 1 (10–30 MHz) in bits 15:14.
const XOSC_CFG: u16 = {
    assert!(XOSC_STARTUP < (1 << 14));
    XOSC_STARTUP | (1 << 14)
};

/// Boot ROM will not jump to a flash image without this.
#[link_section = ".start_block"]
#[used]
static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

/// Keeps `.flash_tables` alive when that feature retargets the section.
#[cfg(feature = "psram-tables")]
#[link_section = ".flash_tables"]
#[used]
static PSRAM_TABLES_LINK_ANCHOR: u32 = 0;

#[hal::entry]
fn main() -> ! {
    info!("=== BPSTuner Fab2 BOOTSEL OTP (24 MHz) ===");
    info!(
        "target pll={:04x} xosc={:04x} startup={} flag_bit=2",
        PLL_CFG, XOSC_CFG, XOSC_STARTUP
    );

    let mut pac = hal::pac::Peripherals::take().unwrap();
    let _core = cortex_m::Peripherals::take().unwrap();

    let watchdog = hal::Watchdog::new(pac.WATCHDOG);
    watchdog.disable();

    let sio = Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    let mut led_d2 = pins.gpio25.into_push_pull_output();
    let mut led_d3 = pins.gpio24.into_push_pull_output();
    led_d2.set_drive_strength(OutputDriveStrength::TwelveMilliAmps);
    led_d3.set_drive_strength(OutputDriveStrength::TwelveMilliAmps);
    led_d2.set_low().ok();
    led_d3.set_low().ok();

    if let Err(e) = start_xosc(&pac.XOSC) {
        error!("xosc failed: {}", e);
        fail(&mut led_d2, &mut led_d3);
    }
    info!("xosc {} Hz stable", XOSC_HZ);
    // OTP accesses are clocked from clk_ref, which must stay ≤ 25 MHz.
    // 24 MHz XOSC meets that. Do not start a PLL and do not divide this up.
    if let Err(e) = clk_ref_xosc(&pac.CLOCKS) {
        error!("clk_ref failed: {}", e);
        fail(&mut led_d2, &mut led_d3);
    }
    info!("clk_ref = xosc {} Hz", XOSC_HZ);

    let rom = hal::rom_data::otp_access::ptr();
    if rom as usize == 0 {
        error!("bootrom otp_access missing");
        fail(&mut led_d2, &mut led_d3);
    }

    match program() {
        Ok(true) => {
            info!("OTP already programmed for 24 MHz BOOTSEL");
            info!("power-cycle with BOOTSEL held; this image does not reboot");
            both_on(&mut led_d2, &mut led_d3);
        }
        Ok(false) => {
            info!("OTP programmed for 24 MHz BOOTSEL");
            info!("power-cycle with BOOTSEL held; this image does not reboot");
            both_on(&mut led_d2, &mut led_d3);
        }
        Err(e) => {
            error!("OTP not changed past the failing step: {}", e);
            error!("enable bit was not set unless both config rows already matched");
            fail(&mut led_d2, &mut led_d3);
        }
    }
}

/// `true` when nothing was written. `false` when this run programmed rows.
fn program() -> Result<bool, &'static str> {
    let mut wrote = false;
    let mut armed = false;

    let pll = read_row(ROW_PLL)?;
    let xosc = read_row(ROW_XOSC)?;
    let mut flags = [Row { ecc: 0, raw: 0 }; 3];
    for (i, row) in ROW_FLAGS.iter().enumerate() {
        flags[i] = read_row(*row)?;
    }
    info!(
        "otp read pll ecc={:04x} raw={:06x} xosc ecc={:04x} raw={:06x}",
        pll.ecc, pll.raw, xosc.ecc, xosc.raw
    );
    info!(
        "otp read flags {:06x} {:06x} {:06x}",
        flags[0].raw, flags[1].raw, flags[2].raw
    );

    // Config rows first. The enable bit stays clear until both match.
    if !row_matches(pll, PLL_CFG) {
        if !row_blank(pll) {
            error!(
                "BOOTSEL_PLL_CFG row {:04x} is {:04x}/{:06x}, not blank and not {:04x}",
                ROW_PLL, pll.ecc, pll.raw, PLL_CFG
            );
            return Err("pll row occupied");
        }
        abort_window(&mut armed);
        info!("write BOOTSEL_PLL_CFG row {:04x} = {:04x}", ROW_PLL, PLL_CFG);
        write_ecc(ROW_PLL, PLL_CFG)?;
        wrote = true;
        let check = read_row(ROW_PLL)?;
        info!(
            "readback pll ecc={:04x} raw={:06x}",
            check.ecc, check.raw
        );
        if !row_matches(check, PLL_CFG) {
            return Err("pll readback");
        }
    }
    if !row_matches(xosc, XOSC_CFG) {
        if !row_blank(xosc) {
            error!(
                "BOOTSEL_XOSC_CFG row {:04x} is {:04x}/{:06x}, not blank and not {:04x}",
                ROW_XOSC, xosc.ecc, xosc.raw, XOSC_CFG
            );
            return Err("xosc row occupied");
        }
        abort_window(&mut armed);
        info!("write BOOTSEL_XOSC_CFG row {:04x} = {:04x}", ROW_XOSC, XOSC_CFG);
        write_ecc(ROW_XOSC, XOSC_CFG)?;
        wrote = true;
        let check = read_row(ROW_XOSC)?;
        info!(
            "readback xosc ecc={:04x} raw={:06x}",
            check.ecc, check.raw
        );
        if !row_matches(check, XOSC_CFG) {
            return Err("xosc readback");
        }
    }

    // Re-read flags in case this function is retried in one boot. It is not,
    // but the copies we are about to OR must be the live values.
    for (i, row) in ROW_FLAGS.iter().enumerate() {
        flags[i] = read_row(*row)?;
    }
    let votes = flag_votes(&flags);
    if votes >= 2 {
        info!("BOOT_FLAGS0 enable already set ({}/3)", votes);
        return Ok(!wrote);
    }

    for (i, row) in ROW_FLAGS.iter().enumerate() {
        if flags[i].raw & FLAG_PLL_XOSC != 0 {
            continue;
        }
        // Present a superset of the bits already burned. A buffer that holds
        // 0 where a fuse is already 1 is rejected and programs nothing.
        let next = (flags[i].raw & 0x00ff_ffff) | FLAG_PLL_XOSC;
        abort_window(&mut armed);
        info!(
            "write BOOT_FLAGS0 row {:04x} = {:06x} (was {:06x})",
            row, next, flags[i].raw
        );
        write_raw(*row, next)?;
        wrote = true;
        let check = read_row(*row)?;
        info!("readback flags row {:04x} raw={:06x}", row, check.raw);
        if check.raw & FLAG_PLL_XOSC == 0 {
            return Err("flag readback");
        }
        flags[i] = check;
    }
    let votes = flag_votes(&flags);
    if votes < 2 {
        return Err("flag votes");
    }
    info!("BOOT_FLAGS0 enable set ({}/3)", votes);
    Ok(!wrote)
}

#[derive(Clone, Copy)]
struct Row {
    ecc: u16,
    raw: u32,
}

fn read_row(row: u16) -> Result<Row, &'static str> {
    let raw = hal::otp::read_raw_word(row as usize).map_err(|_| "otp raw read")?;
    let ecc = hal::otp::read_ecc_word(row as usize).map_err(|_| "otp ecc read")?;
    Ok(Row { ecc, raw })
}

fn row_blank(row: Row) -> bool {
    row.raw & 0x00ff_ffff == 0 && row.ecc == 0
}

/// Data bits and the ECC view both equal the target. A row that only matches
/// after correction is treated as not matching, so the enable bit stays clear.
fn row_matches(row: Row, target: u16) -> bool {
    row.ecc == target && (row.raw & 0xffff) == target as u32
}

fn flag_votes(flags: &[Row; 3]) -> u32 {
    flags
        .iter()
        .filter(|row| row.raw & FLAG_PLL_XOSC != 0)
        .count() as u32
}

/// ROM `otp_access` returns `BOOTROM_ERROR_BAD_ALIGNMENT` (-11) unless the
/// buffer is aligned to the transfer size (2 for ECC, 4 for raw).
#[repr(C, align(4))]
struct OtpBuf {
    bytes: [u8; 4],
}

fn write_ecc(row: u16, value: u16) -> Result<(), &'static str> {
    let le = value.to_le_bytes();
    let mut buf = OtpBuf {
        bytes: [le[0], le[1], 0, 0],
    };
    let rc = unsafe {
        hal::rom_data::otp_access(
            buf.bytes.as_mut_ptr(),
            2,
            (row as u32) | OTP_CMD_WRITE | OTP_CMD_ECC,
        )
    };
    if rc != 0 {
        error!("otp ecc write row {:04x} rc {}", row, rc);
        Err("otp ecc write")
    } else {
        Ok(())
    }
}

fn write_raw(row: u16, value: u32) -> Result<(), &'static str> {
    // Bit 31:24 is not a fuse. Refuse a value that would ask the ROM to
    // program anything outside the 24-bit row.
    if value & !0x00ff_ffff != 0 {
        return Err("otp raw value");
    }
    let le = value.to_le_bytes();
    let mut buf = OtpBuf { bytes: le };
    let rc = unsafe {
        hal::rom_data::otp_access(
            buf.bytes.as_mut_ptr(),
            4,
            (row as u32) | OTP_CMD_WRITE,
        )
    };
    if rc != 0 {
        error!("otp raw write row {:04x} rc {}", row, rc);
        Err("otp raw write")
    } else {
        Ok(())
    }
}

fn start_xosc(xosc: &hal::pac::XOSC) -> Result<(), &'static str> {
    const RANGE_10_30: u32 = 0xaa1;
    const EN_ENABLE: u32 = 0xfab;
    const CTRL_ENABLE_10_30: u32 = (EN_ENABLE << 12) | RANGE_10_30;

    xosc.startup()
        .write(|w| unsafe { w.delay().bits(XOSC_STARTUP) });
    xosc.status().write(|w| w.badwrite().clear_bit_by_one());
    xosc.ctrl().write(|w| unsafe { w.bits(CTRL_ENABLE_10_30) });

    let wrote = xosc.status().read();
    if wrote.badwrite().bit() {
        error!(
            "xosc ctrl write rejected ctrl={:08x} status={:08x}",
            xosc.ctrl().read().bits(),
            wrote.bits()
        );
        return Err("xosc badwrite");
    }
    for _ in 0..1000 {
        let st = xosc.status().read();
        if st.stable().bit() {
            if st.enabled().bit() && st.freq_range().is_10_30mhz() && !st.badwrite().bit() {
                return Ok(());
            }
            return Err("xosc range");
        }
        cortex_m::asm::delay(5_000);
    }
    Err("xosc timeout")
}

fn clk_ref_xosc(clocks: &hal::pac::CLOCKS) -> Result<(), &'static str> {
    clocks.clk_ref_div().write(|w| unsafe { w.int().bits(1) });
    clocks
        .clk_ref_ctrl()
        .modify(|_, w| w.src().xosc_clksrc());
    let mut spun = 0u32;
    while clocks.clk_ref_selected().read().bits() != (1 << 2) {
        spun = spun.wrapping_add(1);
        if spun > 1_000_000 {
            return Err("clk_ref");
        }
    }
    Ok(())
}

fn abort_window(armed: &mut bool) {
    if *armed {
        return;
    }
    *armed = true;
    info!("OTP unchanged; reset during this count to abort");
    for n in 1u32..=3 {
        let left = 4 - n;
        info!("programming in {}s", left);
        // clk_sys is clk_ref (24 MHz). `delay` burns a few cycles per count.
        cortex_m::asm::delay(6_000_000);
    }
}

fn both_on(led_d2: &mut impl OutputPin, led_d3: &mut impl OutputPin) -> ! {
    led_d2.set_high().ok();
    led_d3.set_high().ok();
    loop {
        cortex_m::asm::wfe();
    }
}

fn fail(led_d2: &mut impl OutputPin, led_d3: &mut impl OutputPin) -> ! {
    loop {
        led_d2.set_high().ok();
        led_d3.set_low().ok();
        cortex_m::asm::delay(3_000_000);
        led_d2.set_low().ok();
        led_d3.set_high().ok();
        cortex_m::asm::delay(3_000_000);
    }
}
