//! Board-support constants for BPSTuner Fab2 (RP2350A).
//!
//! GPIO19 is the PSRAM chip select. Do not drive it.
#![allow(dead_code)]

/// System clock — `pll_sys`. 150 MHz is what the DDC budget assumes.
/// From the 24 MHz TCXO: refdiv 2, fbdiv 125, VCO 1500 MHz, postdiv 5×2.
#[cfg(not(feature = "sysclk-300"))]
pub const SYS_CLOCK_HZ: u32 = 150_000_000;
/// Feature `sysclk-300`: same VCO, postdiv 5×1.
#[cfg(feature = "sysclk-300")]
pub const SYS_CLOCK_HZ: u32 = 300_000_000;

/// USB clock — `pll_usb`. refdiv 1, fbdiv 50, VCO 1200 MHz, postdiv 5×5.
pub const USB_CLOCK_HZ: u32 = 48_000_000;

/// 24 MHz TCXO (Y3) into XIN (XOUT open). `init_clocks_and_plls` must be given
/// 24 MHz, not the usual 12 MHz.
pub const XOSC_HZ: u32 = 24_000_000;

// ---------------------------------------------------------------------------
// GPIO map (U8 RP2350A)
// ---------------------------------------------------------------------------

/// I²C0 SDA — `TUN_SDA`. Si2141 only (no AGC DAC on Fab2).
pub const PIN_I2C_SDA: u8 = 0;
/// I²C0 SCL — `TUN_SCL`.
pub const PIN_I2C_SCL: u8 = 1;

/// Si2141 GPIO1 (U1.24). Input.
pub const PIN_TUN_GPIO1: u8 = 2;
/// Si2141 GPIO2 (U1.1). Input.
pub const PIN_TUN_GPIO2: u8 = 3;

/// AD9283 `PWRDWN` (U3.1). Active **HIGH** → drive LOW to run.
pub const PIN_ADC_PWRDWN: u8 = 4;
/// AD9283 `ENCODE` (U3.10) via `R27` 150 Ω. PIO clock at [`ADC_SAMPLE_HZ`].
pub const PIN_ADC_CLK: u8 = 5;
/// AD9283 `D0` (U3.20). Data bus is GPIO6..=13, contiguous, LSB-first.
pub const PIN_ADC_DATA_BASE: u8 = 6;
/// Number of ADC data lines (AD9283 is 8-bit).
pub const ADC_DATA_BITS: u8 = 8;

/// APS6404L `CE#` (`QMI_CS1`) plus `R11` 10 kΩ to +3V3.
/// Idle high (deselected). Not a GPIO output and not PPS.
pub const PIN_QMI_CS1: u8 = 19;

/// J3 sync input `GPI_TTL` (after U10). External 1PPS for `AT+PPSDIFF`.
pub const PIN_SYNC_IN: u8 = 26;
/// `GPI_DRV` (GPIO27). One pin selects which U10 output drives GPIO26.
///
/// U10 is a 74LVC2G125. U6 (74AHC1G04) inverts `GPI_DRV` onto the other `/OE`,
/// so the two buffer outputs are always complements. U2 (TS5A3159) moves with
/// the same net:
///
/// * **Low = 50 Ω buffer.** U2 COM–NC. `R8` 49.9 Ω is across J3. Gate 1
///   (`/OE` = `GPI_DRV`) drives `R30` 1 kΩ into GPIO26. Gate 2 is Hi-Z.
/// * **High = Hi-Z buffer.** U2 COM–NO. `R8` is off J3. Gate 2
///   (`/OE` = `~GPI_DRV`) drives `R29` 1 kΩ into GPIO26. Gate 1 is Hi-Z.
///
/// This does not gate J2. PPS out is U5 (MCP1416), always driven from GPIO29.
/// `GPO_DRV` (GPIO28) is unconnected.
pub const PIN_GPI_DRV: u8 = 27;
/// PPS / GPO to the MCP1416 (`GPO_TTL` → `R7` 49.9 Ω → J2). 5 V, ~50 Ω, no `/OE`.
pub const PIN_PPS_OUT: u8 = 29;

/// D2 anode ← `R12` ← this pin. Active high. Status / tuner-alive.
pub const PIN_LED1: u8 = 25;
/// D3 anode ← `R14` ← this pin. Active high. ADC-alive, then PPS pulse mirror.
pub const PIN_LED2: u8 = 24;

/// Si2141 reference. Same Y3 TCXO, buffered by U9 onto `CLK_TTL_TUN`. Not a GPIO.
pub const TUNER_REF_HZ: u32 = 24_000_000;

// ---------------------------------------------------------------------------
// I²C addresses
// ---------------------------------------------------------------------------

/// Si2141. ADDR is unconnected on Fab2, so the datasheet default **0x60**.
/// Scan still probes 0x61..=0x63 in case the pin is strapped later.
pub const I2C_ADDR_SI2141: u8 = 0x60;
/// Ignored by the tuner scan: an ACK here is not the tuner.
pub const I2C_ADDR_DAC: u8 = 0x0C;
/// DAC081C081 broadcast address. Nothing on Fab2 should answer here.
pub const I2C_ADDR_DAC_BROADCAST: u8 = 0x48;
/// I²C bus speed for bring-up. The Si2141 supports up to 400 kHz.
pub const I2C_BAUD_HZ: u32 = 100_000;

// ---------------------------------------------------------------------------
// Sample-rate / IF plan
// ---------------------------------------------------------------------------

/// ADC sample rate = clk_sys / 6 = 25.000 MHz (integer, low jitter).
pub const ADC_SAMPLE_HZ: u32 = 25_000_000;
/// Low-IF center = Fs/4 = 6.25 MHz (≤ Si2141 7 MHz LIF cap), enables the free
/// `{1,-j,-1,+j}` mixer.
pub const LIF_HZ: u32 = ADC_SAMPLE_HZ / 4; // 6_250_000
/// Working complex rate after the free mix + ÷4 decimation.
pub const WORK_RATE_HZ: u32 = ADC_SAMPLE_HZ / 4; // 6_250_000

// ---------------------------------------------------------------------------
// RF tuning
// ---------------------------------------------------------------------------

/// Default US ATSC **RF** channel at cold boot. Change only this; frequency is
/// derived via [`us_atsc_channel_hz`]. Override at runtime with `AT+TUNE=` /
/// `AT+FREQ=` when `usb-cdc` is enabled.
pub const DEFAULT_RF_CHANNEL: u8 = 7;

/// Center Hz for [`DEFAULT_RF_CHANNEL`] (compile-time derived).
pub const DEFAULT_CENTER_HZ: u32 = match us_atsc_channel_hz(DEFAULT_RF_CHANNEL) {
    Some(hz) => hz,
    None => panic!("DEFAULT_RF_CHANNEL must be a valid US ATSC channel"),
};

/// US ATSC 6 MHz channel center frequency (Hz), or `None` if invalid/out of band.
///
/// Supports ch 2–36 and 38–51 (ch 37 is the 608–614 MHz radio astronomy gap).
pub const fn us_atsc_channel_hz(ch: u8) -> Option<u32> {
    let center = match ch {
        2..=4 => 57_000_000u32 + (ch as u32 - 2) * 6_000_000,
        5..=6 => 79_000_000u32 + (ch as u32 - 5) * 6_000_000,
        7..=13 => 177_000_000u32 + (ch as u32 - 7) * 6_000_000,
        14..=36 => 473_000_000u32 + (ch as u32 - 14) * 6_000_000,
        38..=51 => 617_000_000u32 + (ch as u32 - 38) * 6_000_000,
        _ => return None,
    };
    Some(center)
}

// ---------------------------------------------------------------------------
// Chip serial (RP2350 OTP / bootrom chip_info)
// ---------------------------------------------------------------------------

/// 16 uppercase hex digits: `{wafer_id:08X}{device_id:08X}` from ROM `chip_info`.
/// Filled by [`init_chip_serial`]; safe to read after that (or zeros if never init).
static mut CHIP_SN_HEX: [u8; 16] = *b"0000000000000000";

fn write_u32_hex(out: &mut [u8; 8], v: u32) {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    for i in 0..8 {
        let nibble = ((v >> (28 - 4 * i)) & 0xF) as usize;
        out[i] = HEX[nibble];
    }
}

/// Read RP2350 unique IDs once (bootrom `get_sys_info` ChipInfo). Call before USB
/// if the CDC serial string should match `ATI`.
pub fn init_chip_serial() {
    use rp235x_hal::rom_data::sys_info_api;
    let (wafer, device) = match sys_info_api::chip_info() {
        Ok(Some(info)) => (info.wafer_id, info.device_id),
        _ => (0, 0),
    };
    let mut hi = [0u8; 8];
    let mut lo = [0u8; 8];
    write_u32_hex(&mut hi, wafer);
    write_u32_hex(&mut lo, device);
    // SAFETY: single-threaded boot before Core1 / USB host traffic.
    unsafe {
        CHIP_SN_HEX[..8].copy_from_slice(&hi);
        CHIP_SN_HEX[8..].copy_from_slice(&lo);
    }
}

/// 16-char uppercase hex serial (`wafer_id || device_id`). Lifetime is `'static`
/// after [`init_chip_serial`].
pub fn chip_serial() -> &'static str {
    // SAFETY: filled with ASCII hex only; never mutated after init.
    unsafe { core::str::from_utf8_unchecked(&*core::ptr::addr_of!(CHIP_SN_HEX)) }
}

/// Best-effort reverse map: nearest US ATSC channel for a center frequency.
/// Returns `None` if more than 3 MHz from any channel center.
pub fn us_atsc_hz_to_channel(freq_hz: u32) -> Option<u8> {
    let mut best: Option<(u8, u32)> = None;
    for ch in 2u8..=51 {
        if ch == 37 {
            continue;
        }
        if let Some(c) = us_atsc_channel_hz(ch) {
            let d = freq_hz.abs_diff(c);
            if d <= 3_000_000 {
                match best {
                    None => best = Some((ch, d)),
                    Some((_, bd)) if d < bd => best = Some((ch, d)),
                    _ => {}
                }
            }
        }
    }
    best.map(|(ch, _)| ch)
}
