//! External 1PPS (J3 → GPIO26) vs internal TAI second — `AT+PPSDIFF`.
//!
//! The edge time is latched by PIO1 SM2 ([`crate::pps_pio::PpsIn`]), not by
//! `IO_IRQ_BANK0`, so interrupt latency does not appear in the residual. The pin
//! stays an SIO input so the level read works. Its GPIO IRQ is off; the bank
//! handler only clears a stale flag.
//!
//! Requires `bps-track` + `usb-cdc`. `GPI_DRV` (GPIO27) low selects the 50 Ω
//! input buffer (U10 gate 1 on, `R8` across J3). High selects the Hi-Z input
//! buffer (U10 gate 2 on, `R8` off J3). `AT+PPSHIZ=1` holds that Hi-Z buffer.
//! J2's MCP1416 has no output-enable.

use embedded_hal::digital::OutputPin;
use rp235x_hal as hal;
use rp235x_hal::gpio::{FunctionSio, Interrupt, Pin, PinId, PullType, SioInput};
use rp235x_hal::pac::interrupt;

use crate::board;
use crate::pps_pio::PpsIn;
use crate::timebase::{Time96, Timebase};

/// Reject another latch within 400 ms of the last accepted edge.
///
/// One PIO count is 2 sysclk cycles, and X counts down, so the interval is
/// `last_x.wrapping_sub(new_x)`. This is the edge interval, not the gap
/// between polls: an L1 submit skips a poll, and the next loop (~300 ms
/// later) is often already holding the following PPS.
const DEBOUNCE_COUNTS: u32 = ((crate::timebase::SYS_HZ / 2) * 400 / 1000) as u32;

/// INTR / INTE word for [`board::PIN_SYNC_IN`] (8 pins per word, 4 bits each).
const SYNC_IRQ_REG: usize = (board::PIN_SYNC_IN as usize) / 8;
/// EdgeHigh is the top bit of that pin's nibble. All-IRQ is the whole nibble.
const SYNC_EDGE_HIGH_MASK: u32 = 0x8 << (((board::PIN_SYNC_IN as u32) % 8) * 4);
const SYNC_ALL_IRQ_MASK: u32 = 0xF << (((board::PIN_SYNC_IN as u32) % 8) * 4);

/// `+PPSDIFF` `src` value: PIO1 SM2 latch.
pub const SRC_PIO: u8 = 3;

/// Running stats + enable flag (main only).
pub struct PpsDiff {
    pub enabled: bool,
    last_edge_us: u64,
    /// PIO X of the last accepted edge. `None` until the first accept.
    last_x: Option<u32>,
    pub n: u32,
    pub last_diff_ns: i64,
    mean_ns: f64,
    m2: f64,
    pub last_tai: Time96,
    pub last_gap_ms: u32,
    pub pin_hi: u8,
    pub irq_ok: u8,
    pub n_soft: u32,
    /// 3 = PIO latch. See [`SRC_PIO`].
    pub last_src: u8,
    /// Edges consumed inside the debounce window (bounces).
    n_noise: u32,
    /// Latch popped but not stamped (sample failed, or older than 1 s).
    n_drop: u32,
}

impl PpsDiff {
    pub const fn new() -> Self {
        Self {
            enabled: false,
            last_edge_us: 0,
            last_x: None,
            n: 0,
            last_diff_ns: 0,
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

    fn clear_stats(&mut self) {
        self.n = 0;
        self.last_diff_ns = 0;
        self.mean_ns = 0.0;
        self.m2 = 0.0;
        self.last_edge_us = 0;
        self.last_x = None;
        self.last_gap_ms = 0;
        self.last_tai = Time96::ZERO;
        self.n_soft = 0;
        self.last_src = SRC_PIO;
        self.irq_ok = 0;
        self.n_noise = 0;
        self.n_drop = 0;
    }

    /// Arm capture. GPIO edge IRQ stays off. Drains the PIO FIFO so a rise
    /// from before the command is not the first sample.
    pub fn enable<I, P>(
        &mut self,
        pin: &mut Pin<I, FunctionSio<SioInput>, P>,
        buf_oe: &mut impl OutputPin,
        cap: &mut PpsIn,
    ) where
        I: PinId,
        P: PullType,
    {
        let _ = buf_oe.set_low();
        self.clear_stats();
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
        self.irq_ok = 0;
        if !pps_oe_on {
            let _ = buf_oe.set_high();
        }
    }

    /// Drain one latched edge into the timebase. Re-asserts the 50 Ω buffer
    /// while enabled (unless `AT+PPSHIZ` is holding the Hi-Z path).
    pub fn poll(
        &mut self,
        tb: &mut Timebase,
        now_us: u64,
        buf_oe: &mut impl OutputPin,
        cap: &mut PpsIn,
    ) -> Option<(i64, Time96, u32)> {
        if !self.enabled {
            return None;
        }
        let _ = buf_oe.set_low();

        let hi = pin_is_high();
        self.pin_hi = u8::from(hi);

        // Pop before the debounce check so a bounce does not sit in the FIFO.
        // Compare X here and skip `edge_cyccnt` on a reject: that sample stalls
        // the counter. A same-second bounce is < 400 ms of counts; the next
        // PPS is ~1 s even when this poll is only ~300 ms after the last one.
        let x_edge = cap.pop()?;
        if let Some(prev) = self.last_x {
            if prev.wrapping_sub(x_edge) < DEBOUNCE_COUNTS {
                self.n_noise = self.n_noise.wrapping_add(1);
                return None;
            }
        }

        let Some(edge) = cap.edge_cyccnt(x_edge) else {
            self.n_drop = self.n_drop.wrapping_add(1);
            return None;
        };
        self.last_src = SRC_PIO;

        if self.last_edge_us != 0 {
            let gap = now_us.wrapping_sub(self.last_edge_us);
            self.last_gap_ms = (gap / 1000) as u32;
        } else {
            self.last_gap_ms = 0;
        }
        self.last_edge_us = now_us;
        self.last_x = Some(x_edge);

        let t = tb.stamp_at_cyccnt(edge);
        let diff = Timebase::nearest_second_residual_ns(t);
        self.last_diff_ns = diff;
        self.last_tai = t;

        self.n = self.n.wrapping_add(1);
        let x = diff as f64;
        let delta = x - self.mean_ns;
        self.mean_ns += delta / self.n as f64;
        let delta2 = x - self.mean_ns;
        self.m2 += delta * delta2;

        Some((diff, t, self.last_gap_ms))
    }

    pub fn dropped(&self) -> u32 {
        self.n_drop
    }

    pub fn noise(&self) -> u32 {
        self.n_noise
    }

    /// Kept so the `AT+PPSDIFF?` reply keeps its shape; a capture reports `irq_ok=1`
    /// and `src=3`.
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
