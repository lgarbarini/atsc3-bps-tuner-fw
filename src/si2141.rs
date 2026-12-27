//! Si2141 driver — Linux `si2157` parity for bring-up.
//!
//! Cold init (si2157_init for SI2141):
//!   1. POWER_UP EXTCLK (ERR/EAGAIN OK) — Fab2 TCXO is already on XTAL_I
//!   2. wake `C0 08 01 02 00 00 01` (required)
//!   3. PART_INFO
//!   4. optional patch download (17-byte records)
//!   5. EXIT_BOOTLOADER
//!   6. GET_REV
//!   7. enable IEN properties
//!
//! Command poll matches `si2157_cmd_execute`: after write, read until CTS;
//! only then check ERR. A short “saw busy” wait avoids treating a sticky
//! pre-command 0xC0/0x80 as completion of a new command.

use defmt::Format;
use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;

const CMD_PART_INFO: u8 = 0x02;
const CMD_GET_REV: u8 = 0x11;
const CMD_SET_PROPERTY: u8 = 0x14;
const CMD_EXIT_BOOTLOADER: u8 = 0x01;
const CMD_TUNER_TUNE_FREQ: u8 = 0x41;
const CMD_TUNER_STATUS: u8 = 0x42;
const CMD_AGC_OVERRIDE: u8 = 0x40;

const PROP_DTV_CONFIG_IF_PORT: u16 = 0x0702;
const PROP_DTV_MODE: u16 = 0x0703;
const PROP_DTV_LIF_FREQ: u16 = 0x0706;
const PROP_DTV_LIF_OUT: u16 = 0x0707;
const PROP_DTV_INTERNAL_ZIF: u16 = 0x0710;
const PROP_TUNER_IEN: u16 = 0x0501;
const PROP_ATV_IEN: u16 = 0x0601;
const PROP_DTV_IEN: u16 = 0x0701;

/// DTV_MODE: MODULATION in bits[7:4], BW in bits[3:0].
/// ATSC 3.0 is OFDM in a 6 MHz channel — use **DVBT + 6 MHz** for a flat
/// digital channel filter (ATSC=0 is 8VSB-shaped and wrong for NextGen TV).
const DTV_MODE_DVBT_6MHZ: u16 = (2u16 << 4) | 6; // MOD_DVBT=2, BW_6MHZ=6
/// DTV_OUT_TYPE=LIF_IF1 (0), DTV_AGC_SOURCE=INTERNAL (0) — Si2147_Properties.h
const DTV_CONFIG_IF_PORT_LIF_IF1_INT_AGC: u16 = 0x0000;
/// OFFSET=148 (datasheet). AMP: silicon reset is 27, but strong OTA + AGC
/// rails the AD9283 (pp=255) and kills L1 soft decisions. Default **16** is a
/// better OTA starting point; runtime adapt steps ±4 between min/max.
pub const DTV_LIF_OUT_OFFSET: u16 = 148;
pub const DTV_LIF_OUT_AMP_DEFAULT: u16 = 16;
#[cfg(feature = "bps-track")]
pub const DTV_LIF_OUT_AMP_MIN: u16 = 8;
/// Soft ceiling for software ramp (silicon default amp).
#[cfg(feature = "bps-track")]
pub const DTV_LIF_OUT_AMP_MAX: u16 = 27;
#[cfg(feature = "bps-track")]
pub const DTV_LIF_OUT_AMP_STEP: u16 = 4;
const DTV_LIF_OUT_DEFAULT: u16 = DTV_LIF_OUT_OFFSET | (DTV_LIF_OUT_AMP_DEFAULT << 8);

/// Pack `DTV_LIF_OUT` property value (offset | amp<<8).
#[inline]
pub fn lif_out_data(amp: u16) -> u16 {
    DTV_LIF_OUT_OFFSET | (amp.min(63) << 8)
}
/// DTV_INTERNAL_ZIF fields are bits0..=6 (ATSC..DTMB); silicon default reads
/// back as `0x803f` (all ZIF + a high bit). Writing `0` was rejected (0xC0) on
/// this A10 image — keep bit15, clear standard bits so DVBT (bit2) is LIF.
const DTV_INTERNAL_ZIF_ALL_LIF: u16 = 0x8000;

pub const PART_SI2141: u8 = 41;

/// Human-readable POWER_UP clock mode for logs. Fab2 is always the TCXO.
pub fn power_up_mode_label() -> &'static str {
    "extclk"
}

const STATUS_CTS: u8 = 0x80;
const STATUS_ERR: u8 = 0x40;
const STATUS_TUNINT: u8 = 0x01;

const CTS_POLL_TRIES: u32 = 400;
const CTS_POLL_DELAY_US: u32 = 200;
const CTS_POLL_TRIES_SLOW: u32 = 2000; // ~400 ms

#[derive(Debug, Format, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    I2c,
    CtsTimeout,
    CommandError(u8),
}

#[derive(Debug, Format, Clone, Copy)]
pub struct Rev {
    pub part: u8,
    pub fw_major: u8,
    pub fw_minor: u8,
    pub patch: u16,
    pub chip_rev: u8,
    pub cmp_major: u8,
    pub cmp_minor: u8,
    pub cmp_build: u8,
}

#[derive(Debug, Format, Clone, Copy)]
pub struct PartInfo {
    pub part: u8,
    pub chip_rev: u8,
    pub rom_id: u8,
    pub pmajor: u8,
    pub pminor: u8,
}

#[derive(Debug, Format, Clone, Copy)]
pub struct TunerStatus {
    /// Signed RSSI (SiLabs; typically ~−80..0 on-air).
    pub rssi: i8,
    /// Frequency the tuner reports it is locked to (Hz).
    pub freq_hz: u32,
    /// 0 = DTV, 1 = ATV.
    pub mode: u8,
    pub vco_code: i16,
    pub tc_done: bool,
    pub status: u8,
}

pub struct Si2141<I2C, D> {
    i2c: I2C,
    delay: D,
    addr: u8,
    last_status: u8,
}

impl<I2C, D> Si2141<I2C, D>
where
    I2C: I2c,
    D: DelayNs,
{
    pub fn new(i2c: I2C, delay: D, addr: u8) -> Self {
        Self {
            i2c,
            delay,
            addr,
            last_status: 0,
        }
    }

    pub fn last_status(&self) -> u8 {
        self.last_status
    }

    pub fn set_addr(&mut self, addr: u8) {
        self.addr = addr;
    }

    pub fn read_status(&mut self) -> Result<u8, Error> {
        let mut s = [0u8; 1];
        self.i2c.read(self.addr, &mut s).map_err(|_| Error::I2c)?;
        self.last_status = s[0];
        Ok(s[0])
    }

    /// `si2157_cmd_execute` (Linux media) plus a short settle: write, wait, then poll
    /// the full reply length until CTS. Do not require busy (fast commands are missed)
    /// and do not discard multi-byte replies.
    fn command_inner(
        &mut self,
        cmd: &[u8],
        reply: &mut [u8],
        tolerate_err: bool,
        max_tries: u32,
    ) -> Result<(), Error> {
        let n = 1 + reply.len();
        debug_assert!(n <= 16);
        let mut buf = [0u8; 16];

        if !cmd.is_empty() {
            self.i2c.write(self.addr, cmd).map_err(|_| Error::I2c)?;
            // Prefer to see busy; if we miss it, still poll full replies below.
            for _ in 0..30 {
                let mut s = [0u8; 1];
                if self.i2c.read(self.addr, &mut s).is_err() {
                    break;
                }
                self.last_status = s[0];
                if s[0] & STATUS_CTS == 0 {
                    break;
                }
                self.delay.delay_us(50);
            }
        }

        for _ in 0..max_tries {
            self.i2c
                .read(self.addr, &mut buf[..n])
                .map_err(|_| Error::I2c)?;
            self.last_status = buf[0];
            if buf[0] & STATUS_CTS != 0 {
                if !tolerate_err && buf[0] & STATUS_ERR != 0 {
                    return Err(Error::CommandError(buf[0]));
                }
                if !reply.is_empty() {
                    reply.copy_from_slice(&buf[1..n]);
                }
                return Ok(());
            }
            self.delay.delay_us(CTS_POLL_DELAY_US);
        }
        Err(Error::CtsTimeout)
    }

    fn command(&mut self, cmd: &[u8], reply: &mut [u8]) -> Result<(), Error> {
        self.command_inner(cmd, reply, false, CTS_POLL_TRIES)
    }

    fn write_and_wait(&mut self, cmd: &[u8], tolerate_err: bool) -> Result<(), Error> {
        self.command_inner(cmd, &mut [], tolerate_err, CTS_POLL_TRIES)
    }

    fn write_and_wait_slow(&mut self, cmd: &[u8], tolerate_err: bool) -> Result<(), Error> {
        self.command_inner(cmd, &mut [], tolerate_err, CTS_POLL_TRIES_SLOW)
    }

    /// POWER_UP command bytes for the active clock mode.
    ///
    /// Packing from SiLabs superset `Si2141_Commands.h` / `Si2141_L1_Commands.c`:
    /// - byte2: `clock_mode | (en_xout << 2)` (CLOCK_MODE mask 0x03, EN_XOUT mask 0x07 @ lsb 2)
    /// - CLOCK_MODE_XTAL=1, **CLOCK_MODE_EXTCLK=3** (not 2!)
    /// - EN_XOUT: EN=3, DIS=0; CONFIG_1P8V_INTERNAL_REG=14 (0x0E)
    ///
    /// Linux `si2157` SI2141 XTAL path:
    /// `C0 00 0D 0E 00 01 01 01 01 03` (clock_mode=1, en_xout=3 → 0x0D).
    ///
    /// Fab2: Y3 → U9 is already on XTAL_I. EXTCLK + DIS_XOUT
    /// (`C0 00 03 0E …`, clock_mode=3, en_xout=0 → 0x03). There is no Y1.
    #[inline]
    fn power_up_cmd() -> &'static [u8] {
        &[0xC0, 0x00, 0x03, 0x0E, 0x00, 0x01, 0x01, 0x01, 0x01, 0x03]
    }

    /// True when status shows CTS (command engine alive). `0x00` is *not* ok —
    /// unclocked / dead digital core often ACKs I²C but returns zeros forever.
    #[inline]
    fn status_has_cts(s: u8) -> bool {
        s & STATUS_CTS != 0
    }

    /// Raw POWER_UP write + settle (no CTS handshake). Used when sticky 0xFE
    /// makes normal command_inner treat the pre-write status as completion.
    fn power_up_raw(&mut self) -> Result<u8, Error> {
        let cmd = Self::power_up_cmd();
        self.i2c.write(self.addr, cmd).map_err(|_| Error::I2c)?;
        // XTAL / EXTCLK start needs real wall time; 0xFE often clears only after tens of ms.
        self.delay.delay_ms(50);
        self.read_status()
    }

    /// POWER_UP (EXTCLK + DIS_XOUT).
    ///
    /// Retries until status has **CTS** (and is not pure sticky **0xFE** alone
    /// without progress). Linux treats SI2141 POWER_UP ERR as EAGAIN once —
    /// we need a real CTS bit; bare `0x00` is failure (no clock / dead core).
    pub fn power_up(&mut self) -> Result<(), Error> {
        let cmd = Self::power_up_cmd();
        for attempt in 0..12u8 {
            let s = self.power_up_raw()?;
            // Success: CTS set. 0x80 idle, 0xC0 ERR+CTS (EAGAIN OK on SI2141), etc.
            // Reject pure 0xFE only when we have not yet left bootloader-not-ready;
            // after POWER_UP, 0x80/0xC0 are the healthy answers.
            if Self::status_has_cts(s) && s != 0xFE {
                return Ok(());
            }
            // Also try the full handshake path once in a while.
            if attempt % 3 == 2 {
                let _ = self.write_and_wait_slow(cmd, true);
                self.delay.delay_ms(50);
                let s2 = self.last_status;
                if Self::status_has_cts(s2) && s2 != 0xFE {
                    return Ok(());
                }
            }
            self.delay.delay_ms(30);
        }
        Err(Error::CommandError(self.last_status))
    }

    /// Mandatory wake after POWER_UP (`WAKE_UP` in SiLabs API: `C0 08 …`).
    pub fn power_up_wake(&mut self) -> Result<(), Error> {
        const CMD: &[u8] = &[0xC0, 0x08, 0x01, 0x02, 0x00, 0x00, 0x01];
        let mut last = Error::CtsTimeout;
        for attempt in 0..8u8 {
            // Raw write path — same as POWER_UP; handshake can false-complete on 0xFE.
            if self.i2c.write(self.addr, CMD).is_err() {
                last = Error::I2c;
            } else {
                self.delay.delay_ms(40);
                match self.read_status() {
                    Ok(s) if s == 0x80 => return Ok(()),
                    Ok(s) if Self::status_has_cts(s) && s & STATUS_ERR == 0 => return Ok(()),
                    // CTS+ERR: may clear on next cmd after a good POWER_UP.
                    Ok(s) if Self::status_has_cts(s) => {
                        last = Error::CommandError(s);
                    }
                    Ok(s) => last = Error::CommandError(s),
                    Err(_) => last = Error::I2c,
                }
            }
            let _ = self.power_up_raw();
            self.delay.delay_ms(20 + u32::from(attempt) * 15);
        }
        // Fall back to normal path once
        self.write_and_wait_slow(CMD, false).or(Err(last))
    }

    pub fn part_info(&mut self) -> Result<PartInfo, Error> {
        let mut r = [0u8; 12];
        // Bootloader PART_INFO: use slow poll; tolerate ERR once (some ROMs).
        self.command_inner(&[CMD_PART_INFO], &mut r, true, CTS_POLL_TRIES_SLOW)?;
        Ok(PartInfo {
            chip_rev: r[0] & 0x0F,
            part: r[1],
            pmajor: r[2],
            pminor: r[3],
            rom_id: r[11],
        })
    }

    /// Download Linux `dvb-tuner-si2141-*.fw` (N × 17-byte records).
    pub fn load_firmware(&mut self, fw: &[u8]) -> Result<u32, Error> {
        if fw.is_empty() || fw.len() % 17 != 0 {
            return Err(Error::CommandError(0xFF));
        }
        let mut chunks = 0u32;
        let total = (fw.len() / 17) as u32;
        let mut i = 0;
        while i < fw.len() {
            let len = fw[i] as usize;
            if len == 0 || len > 16 {
                return Err(Error::CommandError(0xFE));
            }
            let cmd = &fw[i + 1..i + 1 + len];
            self.write_and_wait_slow(cmd, false)?;
            chunks += 1;
            i += 17;
            // Pace the bus; long back-to-back streams glitched on the analyzer.
            self.delay.delay_us(200);
            let _ = total;
        }
        Ok(chunks)
    }

    pub fn exit_bootloader(&mut self) -> Result<(), Error> {
        // Long poll: ROM start can sit with CTS clear for tens of ms.
        self.write_and_wait_slow(&[CMD_EXIT_BOOTLOADER, 0x01], false)
    }

    pub fn get_rev(&mut self) -> Result<Rev, Error> {
        // Retry: first attempt after sticky boot can return 0x80-fill (pn=128).
        for _ in 0..4u8 {
            let mut r = [0u8; 9];
            self.command_inner(&[CMD_GET_REV], &mut r, false, CTS_POLL_TRIES_SLOW)?;
            if r[0] != 0x80 && r[0] != 0x00 {
                return Ok(Rev {
                    part: r[0],
                    fw_major: r[1],
                    fw_minor: r[2],
                    patch: u16::from_le_bytes([r[3], r[4]]),
                    cmp_major: r[5],
                    cmp_minor: r[6],
                    cmp_build: r[7],
                    chip_rev: r[8] & 0x0F,
                });
            }
            self.delay.delay_ms(20);
        }
        Err(Error::CommandError(0x80))
    }

    fn set_property(&mut self, prop: u16, data: u16) -> Result<(), Error> {
        // Match Linux si2157_set_params: SET_PROPERTY with rlen=4 (status+3).
        let cmd = [
            CMD_SET_PROPERTY,
            0x00,
            (prop & 0xFF) as u8,
            (prop >> 8) as u8,
            (data & 0xFF) as u8,
            (data >> 8) as u8,
        ];
        let mut r = [0u8; 3];
        self.command(&cmd, &mut r)
    }

    /// SET_PROPERTY and verify with GET_PROPERTY. Hard-fails if value won't stick.
    pub fn set_property_checked(&mut self, prop: u16, data: u16) -> Result<(), Error> {
        let mut last = 0u16;
        for _ in 0..4u8 {
            self.set_property(prop, data)?;
            self.delay.delay_ms(3);
            match self.get_property(prop) {
                Ok(v) if v == data => return Ok(()),
                Ok(v) => last = v,
                Err(e) => {
                    last = 0xFFFF;
                    let _ = e;
                }
            }
            self.delay.delay_ms(5);
        }
        // Encode prop + last readback in the status byte for RTT (prop low 8).
        let _ = last;
        Err(Error::CommandError(0xCE)) // "config error" — property did not stick
    }

    pub fn enable_status_flags(&mut self) -> Result<(), Error> {
        let _ = self.set_property(PROP_TUNER_IEN, 0x0001);
        let _ = self.set_property(PROP_ATV_IEN, 0x0001);
        let _ = self.set_property(PROP_DTV_IEN, 0x0001);
        Ok(())
    }

    /// Configure for ATSC 3.0 (6 MHz OFDM) low-IF sampling and tune.
    ///
    /// Linux `si2157_set_params` order: DTV_MODE → CONFIG_IF_PORT → LIF_FREQ → TUNE.
    /// INTERNAL_ZIF (LIF) and the LIF_OUT amplitude are best-effort so that a rejected
    /// optional property cannot block tuning.
    pub fn tune_atsc_lif(&mut self, freq_hz: u32, lif_khz: u16) -> Result<(), Error> {
        // --- required (Linux parity) ---
        self.set_property_checked(PROP_DTV_MODE, DTV_MODE_DVBT_6MHZ)?;
        self.set_property_checked(PROP_DTV_CONFIG_IF_PORT, DTV_CONFIG_IF_PORT_LIF_IF1_INT_AGC)?;
        self.set_property_checked(PROP_DTV_LIF_FREQ, lif_khz)?;

        // --- optional bring-up knobs ---
        // Prefer all-LIF with high bit preserved; fall back to clearing only DVBT.
        if self
            .set_property_checked(PROP_DTV_INTERNAL_ZIF, DTV_INTERNAL_ZIF_ALL_LIF)
            .is_err()
        {
            let only_dvbt_lif = 0x803fu16 & !(1u16 << 2); // clear DVBT ZIF bit
            let _ = self.set_property_checked(PROP_DTV_INTERNAL_ZIF, only_dvbt_lif);
        }
        let _ = self.set_property_checked(PROP_DTV_LIF_OUT, DTV_LIF_OUT_DEFAULT);
        let _ = self.set_property(0x0708, 0x0000); // DTV_AGC_SPEED AUTO

        // TUNE may need a couple of shots if the first 0x41 was swallowed by sticky CTS.
        let mut lo_ok = false;
        for attempt in 0..4u8 {
            self.tune(freq_hz)?;
            let _ = self.wait_tune(120);
            self.delay.delay_ms(30);
            let st = self.tuner_status()?;
            if st.freq_hz != 0 {
                lo_ok = true;
                break;
            }
            let _ = attempt;
            self.delay.delay_ms(20);
        }

        if !lo_ok {
            return Err(Error::CommandError(0xCF)); // tune did not take
        }

        // Clear any AGC override so the internal AGC tracks. Forced maximum gain
        // saturates the AD9283 on a strong signal.
        let _ = self.agc_override_max(false);
        self.delay.delay_ms(20);
        Ok(())
    }

    /// Set DTV_LIF_OUT amp/offset (for gain backoff when the ADC clips).
    /// Uses plain SET (not checked): mid-session SET after AGC ops can ERR
    /// once without the value being wrong to try.
    pub fn set_lif_out(&mut self, data: u16) -> Result<(), Error> {
        self.set_property(PROP_DTV_LIF_OUT, data)?;
        self.delay.delay_ms(5);
        Ok(())
    }

    /// Set LIF amp only (keeps standard offset).
    pub fn set_lif_amp(&mut self, amp: u16) -> Result<(), Error> {
        self.set_lif_out(lif_out_data(amp))
    }

    /// Raw TUNER_STATUS payload (11 bytes after status) for RTT debug.
    pub fn tuner_status_raw(&mut self) -> Result<([u8; 11], u8), Error> {
        let mut r = [0u8; 11];
        self.command(&[CMD_TUNER_STATUS, 0x00], &mut r)?;
        Ok((r, self.last_status))
    }

    /// Enter Si2141 STANDBY (cmd `0x16`) — lower power; LO/IF off.
    ///
    /// The A10 patch stays in RAM. Wake with [`Self::wake_from_standby`] then
    /// re-apply receive props + tune ([`Self::tune_atsc_lif`]). Do **not**
    /// blindly re-run cold POWER_UP/wake — that poisons a live firmware image
    /// (GET_REV stuck at status fill / subsequent TUNE fails).
    #[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
    pub fn standby(&mut self) -> Result<(), Error> {
        self.write_and_wait(&[0x16, 0x00], true)
    }

    /// True when the A10 image is running and accepts API commands.
    ///
    /// Matches Linux `si2157_init` warm probe (GET_REV pn=41, else XTAL_TRIM).
    #[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
    pub fn is_firmware_running(&mut self) -> bool {
        match self.get_rev() {
            Ok(rev) if rev.part == PART_SI2141 => return true,
            _ => {}
        }
        // PROP 0x0402 XTAL_TRIM — Linux warm check; valid values are 0..15.
        matches!(self.get_property(0x0402), Ok(v) if v < 16)
    }

    /// Leave STANDBY without destroying a live firmware image.
    ///
    /// Linux path: if the chip still answers (warm), skip POWER_UP entirely and
    /// let the next TUNE bring the LO back. Only issue POWER_UP / Si2141 wake
    /// when the digital core is not responding (cold / clock-stop).
    #[cfg(all(feature = "bps-track", feature = "usb-cdc"))]
    pub fn wake_from_standby(&mut self) -> Result<(), Error> {
        if self.is_firmware_running() {
            return Ok(());
        }
        // Digital core not answering — exit standby / restart ref clock path.
        self.power_up()?;
        self.delay.delay_ms(20);
        if self.is_firmware_running() {
            return Ok(());
        }
        // Si2141 cold residue only (bootloader-era wake).
        self.power_up_wake()?;
        self.delay.delay_ms(20);
        if self.is_firmware_running() {
            return Ok(());
        }
        Err(Error::CommandError(self.last_status))
    }

    /// Read back a u16 property (GET_PROPERTY 0x15).
    pub fn get_property(&mut self, prop: u16) -> Result<u16, Error> {
        let cmd = [0x15u8, 0x00, (prop & 0xFF) as u8, (prop >> 8) as u8];
        // reply length 4 including status → 3 payload: reserved, data_lo, data_hi
        let mut r = [0u8; 3];
        self.command_inner(&cmd, &mut r, false, CTS_POLL_TRIES)?;
        Ok(u16::from_le_bytes([r[1], r[2]]))
    }

    pub fn tune(&mut self, freq_hz: u32) -> Result<(), Error> {
        let f = freq_hz.to_le_bytes();
        self.write_and_wait_slow(
            &[
                CMD_TUNER_TUNE_FREQ,
                0x00,
                0x00,
                0x00,
                f[0],
                f[1],
                f[2],
                f[3],
            ],
            false,
        )
    }

    pub fn wait_tune(&mut self, timeout_ms: u32) -> Result<(), Error> {
        let tries = timeout_ms / 5 + 1;
        for _ in 0..tries {
            let s = self.read_status()?;
            if (s & STATUS_CTS) != 0 && (s & STATUS_TUNINT) != 0 {
                return Ok(());
            }
            if (s & STATUS_CTS) != 0 && (s & STATUS_ERR) != 0 {
                return Err(Error::CommandError(s));
            }
            self.delay.delay_ms(5);
        }
        if self.last_status & STATUS_CTS != 0 {
            Ok(())
        } else {
            Err(Error::CtsTimeout)
        }
    }

    pub fn tuner_status(&mut self) -> Result<TunerStatus, Error> {
        // Reply (after status byte), Si2147_L1_TUNER_STATUS:
        //  [0] tcint/rssilint/rssihint
        //  [1] tc/rssil/rssih
        //  [2] rssi (s8)
        //  [3..6] freq Hz LE
        //  [7] mode (0=DTV, 1=ATV)
        //  [8] reserved
        //  [9..10] vco_code LE
        let mut r = [0u8; 11];
        self.command(&[CMD_TUNER_STATUS, 0x00], &mut r)?;
        Ok(TunerStatus {
            rssi: r[2] as i8,
            freq_hz: u32::from_le_bytes([r[3], r[4], r[5], r[6]]),
            mode: r[7] & 1,
            vco_code: i16::from_le_bytes([r[9], r[10]]),
            tc_done: (r[1] & 1) != 0,
            status: self.last_status,
        })
    }

    pub fn agc_override_max(&mut self, force_max: bool) -> Result<(), Error> {
        // FORCE_MAX_GAIN bit0; FORCE_TOP_GAIN bit1
        let arg = if force_max { 0x01 } else { 0x00 };
        self.write_and_wait(&[CMD_AGC_OVERRIDE, arg], false)
    }
}
