//! AT command parser for the single USB-CDC port (AT + log multiplex).
//!
//! Line-oriented, case-insensitive, CR/CRLF terminated (stripped in
//! [`crate::usb_io::service`]). `AT`/`ATI` answer in the USB service path;
//! other verbs queue for `handle_at` on main during idle.
//!
//! ## Log level (`AT+LOG=`)
//!
//! | Level | Unsolicited log |
//! |------:|-----------------|
//! | 0 | Quiet — no `log_write` / `log_fmt` lines |
//! | 1 | Sparse (e.g. L1 OK summaries) |
//! | 2 | Default — hunt cadence, 1s status |
//! | 3 | Verbose — L1B/L1D decode stats + fail detail every job |

#![cfg(feature = "usb-cdc")]

use heapless::String;

/// Runtime operating mode for status / mode machine.
#[cfg(feature = "bps-track")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum OpMode {
    Track = 0,
    Hunt = 1,
    Retune = 2,
    /// Reserved for Project 03 channel scan.
    #[allow(dead_code)]
    Scan = 3,
    /// Tuner (and ADC) low-power; USB AT still live.
    Standby = 4,
}

#[cfg(feature = "bps-track")]
impl OpMode {
    pub fn as_str(self) -> &'static str {
        match self {
            OpMode::Track => "TRACK",
            OpMode::Hunt => "HUNT",
            OpMode::Retune => "RETUNE",
            OpMode::Scan => "SCAN",
            OpMode::Standby => "STANDBY",
        }
    }
}

/// Actions the track loop should apply after parsing an AT line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AtAction {
    /// `AT` ping.
    Ping,
    /// `ATI` identity (name, serial, git, build time).
    Identity,
    /// Soft restart track state (`AT+RST`) — does **not** reboot the MCU.
    Reset,
    /// `AT+TUNE=<ch>` — cooperative retune to US channel.
    TuneChannel(u8),
    /// `AT+FREQ=<hz>` — cooperative retune to absolute Hz.
    TuneFreq(u32),
    /// `AT+CH?`
    QueryChannel,
    /// `AT+DELAY=<ns>`
    SetDelay(i64),
    /// `AT+DELAY?`
    QueryDelay,
    /// `AT+TIME?`
    QueryTime,
    /// `AT+BSID?`
    QueryBsid,
    /// `AT+STATUS?`
    QueryStatus,
    /// `AT+MODE?`
    QueryMode,
    /// `AT+SCAN=…` — not built in v1 without project 03.
    ScanNotImplemented,
    /// `AT+LOG=<0..3>`
    SetLogLevel(u8),
    /// `AT+LOG?`
    QueryLogLevel,
    /// `AT+STANDBY` — Si2141 standby + ADC power-down; stop track/L1.
    Standby,
    /// `AT+WAKE` — exit standby (Si2141 + ADC) and retune last frequency.
    Wake,
    /// `AT+REBOOT` — full MCU reset (normal boot into app).
    Reboot,
    /// `AT+DFU` — reboot into ROM BOOTSEL (UF2 / picoboot).
    Dfu,
    /// `AT+PS=<0..159>` force preamble_structure for L1 (skip boot sig).
    SetPs(u8),
    /// `AT+PS=` clear force (use bootstrap signaling only).
    ClearPs,
    /// `AT+PS?`
    QueryPs,
    /// `AT+PPSDIFF=0|1|<hz>` — external 1PPS (1) or multi-Hz square wave
    /// (`2..=10000` Hz, dividing 1e12 ps) on J3 vs internal TAI timebase.
    SetPpsDiff(u32),
    /// `AT+PPSDIFF?`
    QueryPpsDiff,
    /// `AT+PPSHIZ=1` holds the J3 Hi-Z input buffer. `0` lets PPS / PPSDIFF
    /// select the 50 Ω buffer again.
    SetPpsHiz(bool),
    /// `AT+PPSHIZ?`
    QueryPpsHiz,
    /// `AT+QMI?` — flash/PSRAM interface registers (XIP speed diagnostics).
    QueryQmi,
    /// `AT+PPSJIT?` — jitter of the PPS-in edge stamp correlation.
    QueryPpsJit,
    /// `AT+MEM?` — stack high-water marks and the last fault.
    QueryMem,
    /// `AT+PLP=0|1` — log the L1-Detail PLP table whenever it changes.
    SetPlpLog(bool),
    /// `AT+PLP?` — logging state; prints the current table once.
    QueryPlp,
    /// `AT+PLPCAP=<offset_us>[,<words>]` — one-shot raw ADC capture starting
    /// `offset_us` after the next bootstrap (CP start), streamed over USB as
    /// base64 for the host data-PLP decoder (`tools/plp-host`). `words`
    /// (6.25 Msps samples) trims the window; 0 or absent = the whole buffer.
    PlpCap(u32, u32),
    /// `AT+FREERUN=0|1` — stop (1) or resume (0) all timebase steering, for
    /// measuring the free-running TCXO against PPSDIFF.
    SetFreeRun(bool),
    /// `AT+FREERUN?`
    QueryFreeRun,
    /// `AT+PI=<tau_s>,<lpf_s>` — set locked PI time constant (`10..=200` s)
    /// and phase-error LPF (`0..=60` s).
    SetPi(u16, u16),
    /// `AT+PI?`
    QueryPi,
    /// Parse / unknown command failure (line looked like AT).
    Error,
    /// Noise / empty / non-AT line — do not emit ERROR.
    Ignore,
}

/// Global unsolicited-log verbosity (0=quiet … 3=verbose). Default 2.
static mut LOG_LEVEL: u8 = 2;

pub fn log_level() -> u8 {
    // SAFETY: Core0 only.
    unsafe { LOG_LEVEL }
}

pub fn set_log_level(level: u8) {
    let l = level.min(3);
    // SAFETY: Core0 only.
    unsafe { LOG_LEVEL = l }
}

/// Parse one AT line (no CR/LF).
///
/// Empty and non-AT noise → [`AtAction::Ignore`] (no ERROR on the wire — avoids
/// picocom/USB open spam). Lines that start with `AT` but do not match a verb
/// → [`AtAction::Error`].
pub fn parse(line: &str) -> AtAction {
    let line = line.trim();
    if line.is_empty() {
        return AtAction::Ignore;
    }

    // Case-insensitive match without allocation: ASCII upper compare.
    if eq_ignore_case(line, "AT") {
        return AtAction::Ping;
    }
    if eq_ignore_case(line, "ATI") {
        return AtAction::Identity;
    }
    if eq_ignore_case(line, "AT+RST") {
        return AtAction::Reset;
    }
    if eq_ignore_case(line, "AT+STANDBY") {
        return AtAction::Standby;
    }
    if eq_ignore_case(line, "AT+WAKE") {
        return AtAction::Wake;
    }
    if eq_ignore_case(line, "AT+REBOOT") || eq_ignore_case(line, "AT+RESET") {
        // Hard MCU reboot. (AT+RST is soft track re-hunt only.)
        return AtAction::Reboot;
    }
    if eq_ignore_case(line, "AT+DFU") {
        return AtAction::Dfu;
    }
    if eq_ignore_case(line, "AT+PS?") {
        return AtAction::QueryPs;
    }
    if eq_ignore_case(line, "AT+CH?") {
        return AtAction::QueryChannel;
    }
    if eq_ignore_case(line, "AT+DELAY?") {
        return AtAction::QueryDelay;
    }
    if eq_ignore_case(line, "AT+TIME?") {
        return AtAction::QueryTime;
    }
    if eq_ignore_case(line, "AT+BSID?") {
        return AtAction::QueryBsid;
    }
    if eq_ignore_case(line, "AT+STATUS?") {
        return AtAction::QueryStatus;
    }
    if eq_ignore_case(line, "AT+MODE?") {
        return AtAction::QueryMode;
    }
    if eq_ignore_case(line, "AT+LOG?") {
        return AtAction::QueryLogLevel;
    }
    if eq_ignore_case(line, "AT+PPSDIFF?") {
        return AtAction::QueryPpsDiff;
    }
    if eq_ignore_case(line, "AT+PPSHIZ?") {
        return AtAction::QueryPpsHiz;
    }
    if eq_ignore_case(line, "AT+QMI?") {
        return AtAction::QueryQmi;
    }
    if eq_ignore_case(line, "AT+PPSJIT?") {
        return AtAction::QueryPpsJit;
    }
    if eq_ignore_case(line, "AT+MEM?") {
        return AtAction::QueryMem;
    }
    if eq_ignore_case(line, "AT+PLP?") {
        return AtAction::QueryPlp;
    }
    if eq_ignore_case(line, "AT+FREERUN?") {
        return AtAction::QueryFreeRun;
    }
    if eq_ignore_case(line, "AT+PI?") {
        return AtAction::QueryPi;
    }

    // Prefix forms: AT+TUNE=, AT+FREQ=, AT+DELAY=, AT+LOG=, AT+PS=, AT+SCAN=, AT+PPSDIFF=
    if let Some(rest) = strip_prefix_ci(line, "AT+PS=") {
        let rest = rest.trim();
        if rest.is_empty() {
            return AtAction::ClearPs;
        }
        return match parse_u32(rest) {
            Some(ps) if ps <= 159 => AtAction::SetPs(ps as u8),
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+TUNE=") {
        return match parse_u32(rest) {
            Some(ch) if ch <= 51 => AtAction::TuneChannel(ch as u8),
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+FREQ=") {
        return match parse_u32(rest) {
            Some(hz) if (50_000_000..=900_000_000).contains(&hz) => AtAction::TuneFreq(hz),
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+DELAY=") {
        return match parse_i64(rest) {
            Some(ns) if (-100_000_000..=100_000_000).contains(&ns) => AtAction::SetDelay(ns),
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+LOG=") {
        return match parse_u32(rest) {
            Some(l) if l <= 3 => AtAction::SetLogLevel(l as u8),
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+PPSDIFF=") {
        return match parse_u32(rest.trim()) {
            Some(0) => AtAction::SetPpsDiff(0),
            Some(hz) if (1..=10_000).contains(&hz) && (1_000_000_000_000u64 % hz as u64 == 0) => {
                AtAction::SetPpsDiff(hz)
            }
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+PPSHIZ=") {
        return match parse_u32(rest.trim()) {
            Some(0) => AtAction::SetPpsHiz(false),
            Some(1) => AtAction::SetPpsHiz(true),
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+PLP=") {
        return match parse_u32(rest.trim()) {
            Some(0) => AtAction::SetPlpLog(false),
            Some(1) => AtAction::SetPlpLog(true),
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+PLPCAP=") {
        let mut it = rest.trim().splitn(2, ',');
        let us = it.next().and_then(|v| parse_u32(v.trim()));
        let words = match it.next() {
            Some(v) => parse_u32(v.trim()),
            None => Some(0),
        };
        return match (us, words) {
            (Some(us), Some(w)) if us <= 1_000_000 => AtAction::PlpCap(us, w),
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+FREERUN=") {
        return match parse_u32(rest.trim()) {
            Some(0) => AtAction::SetFreeRun(false),
            Some(1) => AtAction::SetFreeRun(true),
            _ => AtAction::Error,
        };
    }
    if let Some(rest) = strip_prefix_ci(line, "AT+PI=") {
        let mut it = rest.trim().splitn(2, ',');
        let tau = it.next().and_then(|v| parse_u32(v.trim()));
        let lpf = match it.next() {
            Some(v) => parse_u32(v.trim()),
            None => Some(0),
        };
        return match (tau, lpf) {
            (Some(t), Some(l)) if (10..=200).contains(&t) && l <= 60 => {
                AtAction::SetPi(t as u16, l as u16)
            }
            _ => AtAction::Error,
        };
    }
    if strip_prefix_ci(line, "AT+SCAN").is_some() {
        return AtAction::ScanNotImplemented;
    }

    // Only ERROR for things that look like AT commands; silence terminal noise.
    if line.len() >= 2
        && line.as_bytes()[0].to_ascii_uppercase() == b'A'
        && line.as_bytes()[1].to_ascii_uppercase() == b'T'
    {
        AtAction::Error
    } else {
        AtAction::Ignore
    }
}

fn eq_ignore_case(a: &str, b: &str) -> bool {
    if a.len() != b.len() {
        return false;
    }
    a.bytes()
        .zip(b.bytes())
        .all(|(x, y)| x.to_ascii_uppercase() == y.to_ascii_uppercase())
}

fn strip_prefix_ci<'a>(s: &'a str, prefix: &str) -> Option<&'a str> {
    if s.len() < prefix.len() {
        return None;
    }
    let (head, tail) = s.split_at(prefix.len());
    if eq_ignore_case(head, prefix) {
        Some(tail)
    } else {
        None
    }
}

fn parse_u32(s: &str) -> Option<u32> {
    let s = s.trim();
    if s.is_empty() {
        return None;
    }
    let mut v: u32 = 0;
    for b in s.bytes() {
        if !b.is_ascii_digit() {
            return None;
        }
        v = v.checked_mul(10)?.checked_add((b - b'0') as u32)?;
    }
    Some(v)
}

fn parse_i64(s: &str) -> Option<i64> {
    let s = s.trim();
    if s.is_empty() {
        return None;
    }
    let (neg, digits) = if let Some(rest) = s.strip_prefix('-') {
        (true, rest)
    } else {
        (false, s)
    };
    let u = parse_u32(digits)? as i64;
    Some(if neg { -u } else { u })
}

/// Format helpers for responses (fixed capacity).
pub type RespBuf = String<192>;

/// `ATI` body: product, chip serial, git stamp, build time.
///
/// Example:
/// ```text
/// BPSTuner FW 0.1
/// SN: E6632891A3123456
/// GIT: a1b2c3d4e5f6-dirty
/// BUILD: 2026-07-19T18:00:00Z
/// ```
/// Git/build stamped by `build.rs`; SN from RP2350 ROM chip_info.
pub fn fmt_identity() -> RespBuf {
    let mut s = RespBuf::new();
    let _ = core::fmt::Write::write_fmt(
        &mut s,
        format_args!(
            "BPSTuner FW 0.1\r\nSN: {}\r\nGIT: {}\r\nBUILD: {}",
            crate::board::chip_serial(),
            env!("GIT_VERSION"),
            env!("BUILD_TIME"),
        ),
    );
    s
}

#[cfg(test)]
mod tests {
    // Host-side unit tests not built for no_std target; keep for future.
}
