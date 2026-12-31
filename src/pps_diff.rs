//! External 1PPS / multi-Hz reference (J3 → GPIO26) vs internal TAI timebase — `AT+PPSDIFF`.
//!
//! Edges are latched at 1-`clk_sys`-cycle resolution by PIO1 SM2+SM3 into endless
//! DMA rings ([`crate::pps_pio::PpsIn`]).
//!
//! - `AT+PPSDIFF=1`: 1 Hz single-edge mode (`src=3`).
//! - `AT+PPSDIFF=<hz>` (`2..=10000` Hz dividing `1e12` ps): averages `hz`
//!   consecutive edges per 1.000 s bin via unwrapped 64-bit cycle phase (`src=4`).
//!
//! Requires `bps-track` + `usb-cdc`. `GPI_DRV` (GPIO27) low selects the 50 Ω
//! input buffer (U10 gate 1 on, `R8` across J3). High selects the Hi-Z input
//! buffer (U10 gate 2 on, `R8` off J3). `AT+PPSHIZ=1` holds that Hi-Z buffer.

use embedded_hal::digital::OutputPin;
use rp235x_hal as hal;
use rp235x_hal::gpio::{FunctionSio, Interrupt, Pin, PinId, PullType, SioInput};
use rp235x_hal::pac::interrupt;

use crate::board;
use crate::pps_pio::PpsIn;
use crate::timebase::{Time96, Timebase, SYS_HZ};

/// Reject another 1 Hz latch within 400 ms of the last accepted edge (sysclk cycles).
const DEBOUNCE_CYCLES: u32 = ((SYS_HZ * 400) / 1000) as u32;
/// Reject an edge latched more than 1 s before `poll`.
const MAX_EDGE_AGE_CYCLES: u32 = SYS_HZ as u32;
/// Maximum edges drained per `poll()` call in multi-Hz mode.
const MAX_DRAIN_PER_POLL: u32 = 512;

/// INTR / INTE word for [`board::PIN_SYNC_IN`] (8 pins per word, 4 bits each).
const SYNC_IRQ_REG: usize = (board::PIN_SYNC_IN as usize) / 8;
/// EdgeHigh is the top bit of that pin's nibble. All-IRQ is the whole nibble.
const SYNC_EDGE_HIGH_MASK: u32 = 0x8 << (((board::PIN_SYNC_IN as u32) % 8) * 4);
const SYNC_ALL_IRQ_MASK: u32 = 0xF << (((board::PIN_SYNC_IN as u32) % 8) * 4);

/// `+PPSDIFF` `src` value: single-edge PIO1 SM2+SM3 latch (`1 Hz`).
pub const SRC_PIO: u8 = 3;
/// `+PPSDIFF` `src` value: DMA multi-edge averaged PIO1 SM2+SM3 (`2..=10000 Hz`).
pub const SRC_PIO_AVG: u8 = 4;

/// One emitted 1 Hz `+PPSDIFF` sample.
#[derive(Clone, Copy, Debug)]
pub struct PpsSample {
    pub diff_ns: i64,
    pub diff_ps: i64,
    pub tai: Time96,
    pub gap_ms: u32,
    pub edges: u32,
}

#[inline]
fn round_ps_to_ns(ps: i64) -> i64 {
    (ps + ps.signum() * 500) / 1_000
}

/// Convert unwrapped cycle phase (in units of `2^-64` input periods) to
/// picoseconds without intermediate `i128` overflow, rounded to nearest ps.
#[inline]
fn phi_to_ps(phi: i128, t_ps: i128) -> i64 {
    let neg = phi < 0;
    let mag = phi.unsigned_abs();
    let whole = (mag >> 64) as i128;
    let frac = (mag & 0xFFFF_FFFF_FFFF_FFFFu128) as i128;
    let ps_mag = whole * t_ps + ((frac * t_ps + (1i128 << 63)) >> 64);
    if neg {
        -(ps_mag as i64)
    } else {
        ps_mag as i64
    }
}

/// Running stats + enable flag (main only).
pub struct PpsDiff {
    pub enabled: bool,
    /// Configured input rate in Hz (`0` = off, `1` = 1PPS, `2..=10000` = multi-edge avg).
    pub hz: u32,
    last_emit_us: u64,
    /// Core 0 CYCCNT of the last accepted edge. `None` until the first accept.
    last_edge_cyc: Option<u32>,
    /// TAI timestamp of the last accepted edge (for coarse epoch-snap detection).
    last_edge_tai: Option<Time96>,
    pub n: u32,
    pub last_diff_ns: i64,
    pub last_diff_ps: i64,
    pub last_edges: u32,
    mean_ns: f64,
    m2: f64,
    pub last_tai: Time96,
    pub last_gap_ms: u32,
    pub pin_hi: u8,
    pub irq_ok: u8,
    pub n_soft: u32,
    /// 3 = single-edge PIO latch, 4 = multi-edge DMA averaged PIO latch.
    pub last_src: u8,
    /// Edges consumed inside the debounce window (bounces).
    n_noise: u32,
    /// Edges dropped (stale age, DMA ring wrap, or missed cycle).
    n_drop: u32,
    // Multi-Hz phase unwrapper + 1-second boxcar accumulator.
    phi_primed: bool,
    prev_phi_u64: u64,
    unwrapped_phi: i128,
    bin_sum: i128,
    bin_count: u32,
    bin_mid_tai: Time96,
}

impl PpsDiff {
    pub const fn new() -> Self {
        Self {
            enabled: false,
            hz: 0,
            last_emit_us: 0,
            last_edge_cyc: None,
            last_edge_tai: None,
            n: 0,
            last_diff_ns: 0,
            last_diff_ps: 0,
            last_edges: 0,
            mean_ns: 0.0,
            m2: 0.0,
            last_tai: Time96::ZERO,
            last_gap_ms: 0,
            pin_hi: 0,
            irq_ok: 0,
            n_soft: 0,
            last_src: 0,
            n_noise: 0,
            n_drop: 0,
            phi_primed: false,
            prev_phi_u64: 0,
            unwrapped_phi: 0,
            bin_sum: 0,
            bin_count: 0,
            bin_mid_tai: Time96::ZERO,
        }
    }

    pub fn mean_ns(&self) -> i64 {
        self.mean_ns as i64
    }

    pub fn rms_ns(&self) -> u32 {
        if self.n < 2 {
            return 0;
        }
        let var = self.m2 / (self.n as f64);
        if var <= 0.0 {
            0
        } else {
            libm::sqrt(var) as u32
        }
    }

    fn clear_stats(&mut self, hz: u32) {
        self.hz = hz;
        self.n = 0;
        self.last_diff_ns = 0;
        self.last_diff_ps = 0;
        self.last_edges = 0;
        self.mean_ns = 0.0;
        self.m2 = 0.0;
        self.last_emit_us = 0;
        self.last_edge_cyc = None;
        self.last_edge_tai = None;
        self.last_gap_ms = 0;
        self.last_tai = Time96::ZERO;
        self.n_soft = 0;
        self.last_src = if hz > 1 { SRC_PIO_AVG } else { SRC_PIO };
        self.irq_ok = 0;
        self.n_noise = 0;
        self.n_drop = 0;
        self.phi_primed = false;
        self.prev_phi_u64 = 0;
        self.unwrapped_phi = 0;
        self.bin_sum = 0;
        self.bin_count = 0;
        self.bin_mid_tai = Time96::ZERO;
    }

    /// Arm capture at `hz` Hz (`1` = 1PPS single-edge, `2..=10000` = multi-edge
    /// averaging). GPIO edge IRQ stays off. Snaps DMA ring read pointers to
    /// current write pointers so stale pre-arm edges are ignored.
    pub fn enable<I, P>(
        &mut self,
        hz: u32,
        pin: &mut Pin<I, FunctionSio<SioInput>, P>,
        buf_oe: &mut impl OutputPin,
        cap: &mut PpsIn,
    ) where
        I: PinId,
        P: PullType,
    {
        let _ = buf_oe.set_low();
        self.clear_stats(hz);
        disarm_pin_irq(pin);
        cap.drain();

        let hi = pin_is_high();
        self.pin_hi = u8::from(hi);
        self.irq_ok = 1;
        self.enabled = true;
    }

    pub fn disable<I, P>(
        &mut self,
        pin: &mut Pin<I, FunctionSio<SioInput>, P>,
        buf_oe: &mut impl OutputPin,
        pps_oe_on: bool,
        cap: &mut PpsIn,
    ) where
        I: PinId,
        P: PullType,
    {
        disarm_pin_irq(pin);
        cap.drain();
        self.enabled = false;
        self.hz = 0;
        self.irq_ok = 0;
        if !pps_oe_on {
            let _ = buf_oe.set_high();
        }
    }

    fn record_sample(
        &mut self,
        diff_ps: i64,
        tai: Time96,
        now_us: u64,
        edges: u32,
        src: u8,
    ) -> PpsSample {
        let diff_ns = round_ps_to_ns(diff_ps);
        let gap_ms = if self.last_emit_us != 0 {
            (now_us.wrapping_sub(self.last_emit_us) / 1000) as u32
        } else {
            0
        };
        self.last_emit_us = now_us;
        self.last_gap_ms = gap_ms;
        self.last_diff_ns = diff_ns;
        self.last_diff_ps = diff_ps;
        self.last_edges = edges;
        self.last_tai = tai;
        self.last_src = src;

        self.n = self.n.wrapping_add(1);
        let x = diff_ps as f64 * 1e-3;
        let delta = x - self.mean_ns;
        self.mean_ns += delta / self.n as f64;
        let delta2 = x - self.mean_ns;
        self.m2 += delta * delta2;

        PpsSample {
            diff_ns,
            diff_ps,
            tai,
            gap_ms,
            edges,
        }
    }

    /// Drain latched edges into the timebase. Re-asserts the 50 Ω buffer while
    /// enabled (unless `AT+PPSHIZ` is holding the Hi-Z path).
    pub fn poll(
        &mut self,
        tb: &mut Timebase,
        now_us: u64,
        buf_oe: &mut impl OutputPin,
        cap: &mut PpsIn,
    ) -> Option<PpsSample> {
        if !self.enabled || self.hz == 0 {
            return None;
        }
        let _ = buf_oe.set_low();

        let hi = pin_is_high();
        self.pin_hi = u8::from(hi);

        if self.hz == 1 {
            return self.poll_1hz(tb, now_us, cap);
        }
        self.poll_multihz(tb, now_us, cap)
    }

    fn poll_1hz(
        &mut self,
        tb: &mut Timebase,
        now_us: u64,
        cap: &mut PpsIn,
    ) -> Option<PpsSample> {
        let edge = cap.pop_edge_cyccnt()?;
        if let Some(prev) = self.last_edge_cyc {
            if now_us.wrapping_sub(self.last_emit_us) < 2_000_000
                && edge.wrapping_sub(prev) < DEBOUNCE_CYCLES
            {
                self.n_noise = self.n_noise.wrapping_add(1);
                return None;
            }
        }

        let age = crate::timebase::cyccnt().wrapping_sub(edge);
        if age > MAX_EDGE_AGE_CYCLES {
            self.n_drop = self.n_drop.wrapping_add(1);
            return None;
        }
        self.last_edge_cyc = Some(edge);

        let t = tb.stamp_at_cyccnt(edge);
        let diff_ps = Timebase::nearest_second_residual_ps(t);
        Some(self.record_sample(diff_ps, t, now_us, 1, SRC_PIO))
    }

    fn poll_multihz(
        &mut self,
        tb: &mut Timebase,
        now_us: u64,
        cap: &mut PpsIn,
    ) -> Option<PpsSample> {
        let hz = self.hz;
        let t_cyc = (SYS_HZ / hz as u64) as u32;
        let min_cyc = t_cyc / 2;
        let max_cyc = t_cyc.saturating_add(min_cyc);
        let t_ns = (1_000_000_000u64 / hz as u64) as i64;
        let t_ps = (1_000_000_000_000u64 / hz as u64) as i128;

        let now_cyc = crate::timebase::cyccnt();
        tb.sync(now_cyc);

        for _ in 0..MAX_DRAIN_PER_POLL {
            let Some(edge) = cap.pop_edge_cyccnt() else {
                break;
            };

            if let Some(prev) = self.last_edge_cyc {
                let dt_cyc = edge.wrapping_sub(prev);
                if dt_cyc < min_cyc {
                    self.n_noise = self.n_noise.wrapping_add(1);
                    continue;
                }
                if dt_cyc > max_cyc {
                    // Missed edge(s) or DMA ring wrap: account for drops and
                    // discard the partial bin so bin centroids stay exact.
                    let missed = ((dt_cyc as u64 + min_cyc as u64) / t_cyc as u64)
                        .saturating_sub(1)
                        .max(1) as u32;
                    self.n_drop = self.n_drop.wrapping_add(missed);
                    self.bin_count = 0;
                    self.bin_sum = 0;
                }
            }

            let Some(t) = tb.stamp_at_cyccnt_synced(now_cyc, edge) else {
                self.n_drop = self.n_drop.wrapping_add(1);
                self.bin_count = 0;
                self.bin_sum = 0;
                self.phi_primed = false;
                self.last_edge_cyc = Some(edge);
                self.last_edge_tai = None;
                continue;
            };

            // Detect coarse epoch snap (>50 µs jump in TAI) so pre- and
            // post-snap edges never mix in one average bin.
            if let Some(prev_t) = self.last_edge_tai {
                let coarse_jump = if t.sec.abs_diff(prev_t.sec) > 2 {
                    true
                } else {
                    let dt_ns = Time96::diff_ns(t, prev_t);
                    (dt_ns - t_ns).abs() > 50_000
                };
                if coarse_jump {
                    self.bin_count = 0;
                    self.bin_sum = 0;
                    self.phi_primed = false;
                }
            }

            self.last_edge_cyc = Some(edge);
            self.last_edge_tai = Some(t);

            // Exact wrapped cycle phase: `(t * hz) mod 1` in units of 2^-64 cycles.
            let sub = ((t.frac as u64) << 32) | (t.nco as u64);
            let phi_u64 = ((sub as u128).wrapping_mul(hz as u128)) as u64;
            if !self.phi_primed {
                self.prev_phi_u64 = phi_u64;
                self.unwrapped_phi = (phi_u64 as i64) as i128;
                self.phi_primed = true;
            } else {
                let d_phi = phi_u64.wrapping_sub(self.prev_phi_u64) as i64;
                self.prev_phi_u64 = phi_u64;
                self.unwrapped_phi += d_phi as i128;
            }

            if self.bin_count == hz / 2 {
                self.bin_mid_tai = t;
            }
            self.bin_sum += self.unwrapped_phi;
            self.bin_count += 1;

            if self.bin_count == hz {
                let n128 = hz as i128;
                let mean_phi = if self.bin_sum >= 0 {
                    (self.bin_sum + n128 / 2) / n128
                } else {
                    (self.bin_sum - n128 / 2) / n128
                };
                let diff_ps = phi_to_ps(mean_phi, t_ps);
                let mid_tai = self.bin_mid_tai;
                self.bin_count = 0;
                self.bin_sum = 0;
                return Some(self.record_sample(diff_ps, mid_tai, now_us, hz, SRC_PIO_AVG));
            }
        }
        None
    }

    pub fn dropped(&self) -> u32 {
        self.n_drop
    }

    pub fn noise(&self) -> u32 {
        self.n_noise
    }

    /// Always 0; `AT+PPSDIFF?` emits this slot alongside `irq_ok=1` and `src=3|4`.
    pub fn isr_edges(&self) -> u32 {
        0
    }

    pub fn inte_edge_high(&self) -> bool {
        (proc0_inte2() & SYNC_EDGE_HIGH_MASK) != 0
    }
}

fn disarm_pin_irq<I, P>(pin: &mut Pin<I, FunctionSio<SioInput>, P>)
where
    I: PinId,
    P: PullType,
{
    pin.set_interrupt_forced(Interrupt::EdgeHigh, false);
    pin.set_interrupt_forced(Interrupt::EdgeLow, false);
    pin.set_interrupt_enabled(Interrupt::EdgeHigh, false);
    pin.set_interrupt_enabled(Interrupt::EdgeLow, false);
    pin.clear_interrupt(Interrupt::EdgeHigh);
    pin.clear_interrupt(Interrupt::EdgeLow);
    clear_sync_irq();
    clear_sync_force();
}

/// Bank0 ISR. PPSDIFF does not enable this pin's IRQ. If a stale flag is
/// set, clear it and return — do not read CYCCNT.
#[interrupt]
fn IO_IRQ_BANK0() {
    clear_sync_irq();
    clear_sync_force();
}

#[inline]
fn proc0_inte2() -> u32 {
    let io = unsafe { &*hal::pac::IO_BANK0::PTR };
    io.proc0_inte(SYNC_IRQ_REG).read().bits()
}

/// W1C clear of all four IRQ kinds for [`board::PIN_SYNC_IN`].
fn clear_sync_irq() {
    let io = unsafe { &*hal::pac::IO_BANK0::PTR };
    io.intr(SYNC_IRQ_REG)
        .write(|w| unsafe { w.bits(SYNC_ALL_IRQ_MASK) });
}

fn clear_sync_force() {
    let io = unsafe { &*hal::pac::IO_BANK0::PTR };
    let reg = io.proc0_intf(SYNC_IRQ_REG);
    unsafe {
        let ptr = reg.as_ptr();
        core::ptr::write_volatile((ptr as usize + 0x3000) as *mut u32, SYNC_ALL_IRQ_MASK);
    }
}

#[inline]
fn pin_is_high() -> bool {
    let sio = unsafe { &*hal::pac::SIO::PTR };
    let bits = sio.gpio_in().read().bits();
    (bits & (1u32 << board::PIN_SYNC_IN)) != 0
}
