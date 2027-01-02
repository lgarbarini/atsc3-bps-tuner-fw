//! AD9283 8-bit parallel capture via PIO + DMA.
//!
//! Two PIO0 state machines, both clocked at 50 MHz (`clk_sys`/3):
//!
//! * **SM0 — encode clock.** Toggles `ADC_CLK` (GPIO5) high/low, 2 cycles per
//!   period → a free-running **25.000 MHz** 50 %-duty ENCODE clock. Runs forever
//!   so the ADC is always clocked, independent of whether we're capturing.
//!   Callers should set GPIO5 pad to **2 mA + slow slew** (see `main`) to limit
//!   RF coupling; harmonics of 25 MHz sit in-band on some ATSC channels.
//! * **SM1 — sampler.** `in pins, 8` once per ADC period (2 cycles, phase-locked
//!   to SM0 since both divide the same `clk_sys`/3), reading the contiguous data
//!   bus GPIO6..=13. Autopush packs 4 samples into each 32-bit FIFO word; DMA
//!   streams those words to RAM.
//!
//! Byte order: ISR shifts right, so within each `u32` the four samples are in
//! capture order as little-endian bytes — `word.to_le_bytes() == [s0,s1,s2,s3]`.
//!
//! NOTE (bench): the exact sampling instant relative to the ADC's data-valid
//! window depends on the SM0/SM1 start phase and the AD9283 output delay. If the
//! captured data looks like it's straddling transitions, nudge the sampler phase
//! by adding a `[1]` delay to the clock program or an extra `nop` to the sampler.

use rp235x_hal::dma::{single_buffer, Channel, CH0};
use rp235x_hal::pac::PIO0;
use rp235x_hal::pio::{
    PIOBuilder, PinDir, Rx, ShiftDirection, StateMachine, UninitStateMachine, PIO, SM0, SM1,
};

use crate::board;

/// PIO clock divisor: `clk_sys` (150 MHz) / 50 MHz = 3.0 (integer → low jitter).
const PIO_DIV_INT: u16 = (board::SYS_CLOCK_HZ / 50_000_000) as u16;
const PIO_DIV_FRAC: u8 = 0;
/// Sampler divisor. The edge-locked 300 MHz sampler runs at clk_sys.
#[cfg(not(feature = "sysclk-300"))]
const SAMP_DIV_INT: u16 = PIO_DIV_INT;
#[cfg(feature = "sysclk-300")]
const SAMP_DIV_INT: u16 = 1;
const _: () = assert!(board::PIN_ADC_CLK == 5, "sampler program waits on gpio 5");

pub struct AdcCapture {
    rx: Option<Rx<(PIO0, SM1)>>,
    ch: Option<Channel<CH0>>,
    // The running SMs are kept alive so their pins keep driving/sampling.
    _clk_sm: StateMachine<(PIO0, SM0), rp235x_hal::pio::Running>,
    _samp_sm: StateMachine<(PIO0, SM1), rp235x_hal::pio::Running>,
    /// Sampler program start (instruction memory offset), for the `jmp`
    /// issued before each gated start.
    samp_offset: u8,
}

// PIO0 registers for the gated sampler start. RP2350 atomic aliases:
// +0x2000 set, +0x3000 clear.
const PIO0_BASE: usize = 0x5020_0000;
const PIO0_CTRL_SET: *mut u32 = (PIO0_BASE + 0x2000) as *mut u32;
const PIO0_CTRL_CLR: *mut u32 = (PIO0_BASE + 0x3000) as *mut u32;
const PIO0_FSTAT: *const u32 = (PIO0_BASE + 0x004) as *const u32;
const PIO0_RXF1: *const u32 = (PIO0_BASE + 0x024) as *const u32;
const PIO0_SM1_INSTR: *mut u32 = (PIO0_BASE + 0x0d8 + 0x18) as *mut u32;
const SAMP_ENABLE: u32 = 1 << 1;
const SAMP_RESTART: u32 = 1 << 5;
const SAMP_RXEMPTY: u32 = 1 << 9;

/// Words found in the sampler FIFO at the last gated start (diagnostic).
pub static mut LAST_FLUSHED: u32 = 0;

/// Stop the sampler, empty its RX FIFO, clear its shift state, and point it
/// at the top of its program. Returns how many stale words were dropped.
fn sampler_stop_flush(offset: u8) -> u32 {
    unsafe {
        core::ptr::write_volatile(PIO0_CTRL_CLR, SAMP_ENABLE);
        let mut n = 0u32;
        while core::ptr::read_volatile(PIO0_FSTAT) & SAMP_RXEMPTY == 0 && n < 16 {
            let _ = core::ptr::read_volatile(PIO0_RXF1);
            n += 1;
        }
        core::ptr::write_volatile(PIO0_CTRL_SET, SAMP_RESTART);
        // `jmp offset` (JMP always = 0x0000 | address).
        core::ptr::write_volatile(PIO0_SM1_INSTR, offset as u32);
        n
    }
}

/// Read CYCCNT, then enable the sampler. RAM-resident, calls nothing, so
/// the gap between the two is a fixed few cycles.
#[cfg_attr(not(feature = "psram-tables"), link_section = ".data.ramfunc")]
#[cfg_attr(feature = "psram-tables", link_section = ".sram_text")]
#[inline(never)]
unsafe extern "C" fn sampler_go_ram(ctrl_set: *mut u32, enable: u32) -> u32 {
    let c = core::ptr::read_volatile(0xE000_1004 as *const u32);
    core::ptr::write_volatile(ctrl_set, enable);
    c
}

impl AdcCapture {
    /// Install both programs, start the clock + sampler, and take the DMA channel.
    ///
    /// `clk_pin` must be GPIO5 and `data_*` pins GPIO6..=13, all already
    /// reconfigured to [`FunctionPio0`]. They are passed as ids only — ownership
    /// stays with the caller's `Pins` (the PIO drives them by number).
    pub fn new(
        mut pio: PIO<PIO0>,
        clk_sm: UninitStateMachine<(PIO0, SM0)>,
        samp_sm: UninitStateMachine<(PIO0, SM1)>,
        ch: Channel<CH0>,
    ) -> Self {
        use pio_proc::pio_asm;

        // SM0: square-wave ENCODE clock on the SET pin (GPIO5).
        let clk_prog = pio_asm!(
            ".wrap_target",
            "    set pins, 1",
            "    set pins, 0",
            ".wrap"
        );
        // SM1: sample the 8 data pins once per ADC period (2 cycles).
        #[cfg(not(feature = "sysclk-300"))]
        let samp_prog = pio_asm!(".wrap_target", "    in pins, 8 [1]", ".wrap");
        // 300 MHz: the free-running sampler above stalls when the RX FIFO is
        // full between captures and resumes on either half of the ADC clock.
        // At 150 MHz both halves land on valid data. At 300 MHz the input
        // synchronizer is ~7 ns shorter and one half samples the transition,
        // so about half the captures were garbage. Here the sampler runs at
        // clk_sys (12 cycles per ADC period), finds the ENCODE rising edge on
        // the pin itself, and samples a fixed 7 cycles (~23 ns) after it sees
        // the edge: mid-way through the AD9283 data-valid window.
        #[cfg(feature = "sysclk-300")]
        let samp_prog = pio_asm!(
            ".wrap_target",
            "    wait 0 gpio 5",
            "    wait 1 gpio 5 [6]",
            "    in pins, 8",
            ".wrap"
        );

        let clk_installed = pio.install(&clk_prog.program).unwrap();
        let samp_installed = pio.install(&samp_prog.program).unwrap();
        let samp_offset = samp_installed.offset();

        // --- clock SM ---
        let (mut clk, _, _) = PIOBuilder::from_installed_program(clk_installed)
            .set_pins(board::PIN_ADC_CLK, 1)
            .clock_divisor_fixed_point(PIO_DIV_INT, PIO_DIV_FRAC)
            .build(clk_sm);
        clk.set_pindirs([(board::PIN_ADC_CLK, PinDir::Output)]);

        // --- sampler SM ---
        let (mut samp, rx, _) = PIOBuilder::from_installed_program(samp_installed)
            .in_pin_base(board::PIN_ADC_DATA_BASE)
            .in_shift_direction(ShiftDirection::Right)
            .autopush(true)
            .push_threshold(32)
            .clock_divisor_fixed_point(SAMP_DIV_INT, PIO_DIV_FRAC)
            .build(samp_sm);
        // Data pins are inputs.
        samp.set_pindirs(
            (0..board::ADC_DATA_BITS).map(|i| (board::PIN_ADC_DATA_BASE + i, PinDir::Input)),
        );

        // Start the clock first, then the sampler, so the sampler latches a
        // settled bus.
        let clk = clk.start();
        let samp = samp.start();
        // The sampler only runs during a capture (see `capture_stamped`).
        let _ = sampler_stop_flush(samp_offset);

        Self {
            rx: Some(rx),
            ch: Some(ch),
            _clk_sm: clk,
            _samp_sm: samp,
            samp_offset,
        }
    }

    /// Fill `buf` (packed 4 samples/word) with one DMA burst, blocking until
    /// complete. Returns the same buffer so the caller can reuse it.
    pub fn capture(&mut self, buf: &'static mut [u32]) -> &'static mut [u32] {
        self.capture_stamped(buf).0
    }

    /// [`Self::capture`], also returning this core's CYCCNT at the first sample.
    ///
    /// The sampler is stopped between captures so stale FIFO and shift-register
    /// contents cannot precede the first sample. The DMA is armed first, then a
    /// RAM-resident routine reads CYCCNT and enables the sampler with interrupts
    /// off, so no XIP miss or IRQ can separate the stamp from sample 0.
    pub fn capture_stamped(&mut self, buf: &'static mut [u32]) -> (&'static mut [u32], u32) {
        self.capture_stamped_while(buf, || {})
    }

    /// Same as [`Self::capture_stamped`], polling `on_wait` while the DMA
    /// transfer is in flight.
    #[cfg_attr(not(feature = "bps-track"), allow(dead_code))]
    pub fn capture_stamped_while(
        &mut self,
        buf: &'static mut [u32],
        mut on_wait: impl FnMut(),
    ) -> (&'static mut [u32], u32) {
        let ch = self.ch.take().unwrap();
        let rx = self.rx.take().unwrap();
        let flushed = sampler_stop_flush(self.samp_offset);
        unsafe { LAST_FLUSHED = flushed };
        let transfer = single_buffer::Config::new(ch, rx, buf).start();
        let cyc = cortex_m::interrupt::free(|_| unsafe {
            sampler_go_ram(PIO0_CTRL_SET, SAMP_ENABLE)
        });
        while !transfer.is_done() {
            on_wait();
        }
        let (ch, rx, buf) = transfer.wait();
        let _ = sampler_stop_flush(self.samp_offset);
        self.ch = Some(ch);
        self.rx = Some(rx);
        (buf, cyc)
    }
}

/// Unpack a captured word buffer into individual u8 samples via a closure,
/// avoiding a second large buffer. `f` is called with each sample in order.
#[inline]
#[allow(dead_code)]
pub fn for_each_sample(words: &[u32], mut f: impl FnMut(u8)) {
    for w in words {
        let b = w.to_le_bytes();
        f(b[0]);
        f(b[1]);
        f(b[2]);
        f(b[3]);
    }
}
