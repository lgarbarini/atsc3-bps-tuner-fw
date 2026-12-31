//! PIO 1 PPS output, status LED, and dual-interleaved PPS-input capture.
//!
//! - **SM0** → GPIO29 (`PIN_PPS_OUT` → MCP1416 → J2)
//! - **SM1** → GPIO24 (`PIN_LED2`, D3)
//! - **SM2 + SM3** → phase-staggered zero-drift down-counters on GPIO26
//!   (`PIN_SYNC_IN`, J3). Started simultaneously 1 `clk_sys` cycle apart;
//!   combining both latches gives 1-`clk_sys`-cycle resolution (6.67 ns at
//!   150 MHz, 3.33 ns at 300 MHz) locked 1:1 to Core 0 `CYCCNT`.
//!
//! SM0 and SM1 share a free-running `pull noblock` program: once armed on the
//! first whole-second edge, they keep pulsing at 1 Hz in hardware lockstep even
//! if Core 0 stalls, while Core 0 writes one trimmed `low_count` word per second
//! to track the NCO addend and PI phase corrections to the single cycle.
//!
//! GPIO19 is PSRAM CS. Do not claim it here. PIO0 SM0/SM1 are the ADC.

use core::sync::atomic::{fence, Ordering};

use pio::{
    Instruction, InstructionOperands, JmpCondition, MovDestination, MovOperation, MovSource,
    SetDestination,
};
use rp235x_hal::dma::{Channel, CH1, CH2};
use rp235x_hal::pac::{dma::ch::ch_ctrl_trig::TREQ_SEL_A, DMA, PIO1};
use rp235x_hal::pio::{
    PIOBuilder, PinDir, Rx, StateMachine, Stopped, Tx, UninitStateMachine, PIO, SM0, SM1, SM2, SM3,
};

use crate::board;
use crate::timebase::{Timebase, SYS_HZ, TAI_UTC_OFFSET_S};

/// High time of the PPS / LED pulse (milliseconds).
pub const PULSE_MS: u32 = 100;

/// Sysclk cycles for the high phase.
pub const PULSE_CYCLES: u32 = (SYS_HZ as u32 / 1000) * PULSE_MS;

/// `PpsOut` high loop count: `set pins, 1` (1) + `mov y, isr` (1) + `jmp y--`
/// (`HIGH_COUNT + 1`) = `PULSE_CYCLES`.
const HIGH_COUNT: u32 = PULSE_CYCLES - 3;

/// `PpsOut` default low loop count (held in X for `pull noblock` fallback):
/// `set pins, 0` (1) + `pull noblock` (1) + `mov y, osr` (1) + `jmp y--`
/// (`LOW_COUNT + 1`) = `SYS_HZ - PULSE_CYCLES`.
const DEFAULT_LOW_COUNT: u32 = (SYS_HZ as u32) - PULSE_CYCLES - 4;

/// Do not arm the initial edge closer than this (cycles).
const MIN_DELAY_CYCLES: u64 = SYS_HZ / 1_500; // ~667 µs

/// Guard band around the falling-edge `pull noblock` (cycles) where Core 0
/// avoids writing TX0/TX1 so FIFO consumption is never ambiguous.
const PULL_GUARD_CYCLES: u32 = (SYS_HZ / 100) as u32; // 10 ms

/// Window before `pull noblock` in which the next second's `low_count` is queued.
const QUEUE_WINDOW_CYCLES: u32 = ((SYS_HZ * 3) / 4) as u32; // 750 ms

/// Valid single-second hardware period bounds; outside this, re-sync cleanly.
const MIN_PERIOD_CYCLES: u32 = PULSE_CYCLES + (SYS_HZ / 10) as u32;
const MAX_PERIOD_CYCLES: u32 = (SYS_HZ as u32) + (SYS_HZ as u32 / 2);

const PIO1_BASE: usize = 0x5030_0000;
const PIO1_CTRL_SET: *mut u32 = (PIO1_BASE + 0x2000) as *mut u32;
const PIO1_CTRL_CLR: *mut u32 = (PIO1_BASE + 0x3000) as *mut u32;
const PIO1_FSTAT: *const u32 = (PIO1_BASE + 0x004) as *const u32;
const PIO1_TXF0: *mut u32 = (PIO1_BASE + 0x010) as *mut u32;
const PIO1_TXF1: *mut u32 = (PIO1_BASE + 0x014) as *mut u32;
const PIO1_RXF2_ADDR: u32 = (PIO1_BASE + 0x028) as u32;
const PIO1_RXF3_ADDR: u32 = (PIO1_BASE + 0x02C) as u32;

/// Endless hardware DMA rings for PIO1 SM2 (even) and SM3 (odd) capture FIFOs.
/// 128 words (512 B) per channel = 128 ms @ 1 kHz, 25.6 ms @ 5 kHz, 12.8 ms @ 10 kHz.
const CAP_RING_WORDS: usize = 128;
const CAP_RING_MASK: usize = CAP_RING_WORDS - 1;
/// `RING_SIZE = 9` wraps the low 9 bits of `WRITE_ADDR` (2^9 = 512 bytes).
const CAP_RING_SIZE_BITS: u8 = 9;

#[repr(C, align(512))]
struct CapDmaRing([u32; CAP_RING_WORDS]);

static mut CAP_RING_EVEN: CapDmaRing = CapDmaRing([0; CAP_RING_WORDS]);
static mut CAP_RING_ODD: CapDmaRing = CapDmaRing([0; CAP_RING_WORDS]);

/// Configure an RP2350 DMA channel in endless write-ring mode draining a PIO RX FIFO.
unsafe fn start_cap_dma(ch_idx: usize, rxf_addr: u32, ring_addr: u32, treq: TREQ_SEL_A) {
    let dma = &*DMA::PTR;
    let ch = dma.ch(ch_idx);
    ch.ch_ctrl_trig().write(|w| w.en().clear_bit());
    ch.ch_read_addr().write(|w| w.bits(rxf_addr));
    ch.ch_write_addr().write(|w| w.bits(ring_addr));
    ch.ch_trans_count()
        .write(|w| w.mode().endless().count().bits(1));
    ch.ch_ctrl_trig().write(|w| {
        w.en()
            .set_bit()
            .data_size()
            .size_word()
            .incr_read()
            .clear_bit()
            .incr_write()
            .set_bit()
            .ring_size()
            .bits(CAP_RING_SIZE_BITS)
            .ring_sel()
            .set_bit()
            .chain_to()
            .bits(ch_idx as u8)
            .treq_sel()
            .variant(treq)
            .irq_quiet()
            .set_bit()
    });
}

#[inline]
fn cap_dma_wr_idx(ch_idx: usize, ring_base: u32) -> usize {
    let addr = unsafe { (&*DMA::PTR).ch(ch_idx).ch_write_addr().read().bits() };
    ((addr.wrapping_sub(ring_base) as usize) >> 2) & CAP_RING_MASK
}

const SM01_ENABLE: u32 = 0b0011;
const SM01_RESTART: u32 = 0b0011 << 4;
const SM23_ENABLE: u32 = 0b1100;
const SM23_RESTART: u32 = 0b1100 << 4;

fn mov_x_ones() -> Instruction {
    Instruction {
        operands: InstructionOperands::MOV {
            destination: MovDestination::X,
            op: MovOperation::Invert,
            source: MovSource::NULL,
        },
        delay: 0,
        side_set: None,
    }
}

fn jmp_to(address: u8) -> Instruction {
    Instruction {
        operands: InstructionOperands::JMP {
            condition: JmpCondition::Always,
            address,
        },
        delay: 0,
        side_set: None,
    }
}

fn set_pins_low() -> Instruction {
    Instruction {
        operands: InstructionOperands::SET {
            destination: SetDestination::PINS,
            data: 0,
        },
        delay: 0,
        side_set: None,
    }
}

fn pull_noblock() -> Instruction {
    Instruction {
        operands: InstructionOperands::PULL {
            if_empty: false,
            block: false,
        },
        delay: 0,
        side_set: None,
    }
}

/// Dual-pin free-running PPS driver (GPIO29 + GPIO24).
pub struct PpsOut {
    sm_pps: StateMachine<(PIO1, SM0), Stopped>,
    sm_led: StateMachine<(PIO1, SM1), Stopped>,
    tx_pps: Tx<(PIO1, SM0)>,
    tx_led: Tx<(PIO1, SM1)>,
    pps_offset: u8,
    running: bool,
    /// CYCCNT of the current/upcoming rising edge (`edge_tai_sec`).
    edge_cyccnt: u32,
    /// TAI second of `edge_cyccnt`.
    edge_tai_sec: u32,
    /// Hardware period (cycles) queued into TX0/TX1 for `edge_tai_sec -> +1`.
    pending_period: Option<u32>,
    oe_on: bool,
    n_armed: u32,
    /// Consecutive failed arm attempts (diagnostic).
    pub n_skip: u32,
}

impl PpsOut {
    /// Install the free-running output program on SM0 (PPS) and SM1 (LED), and
    /// the dual-interleaved zero-drift capture program on SM2 + SM3. Output pins
    /// must already be `FunctionPio1`. GPIO26 stays an SIO input.
    pub fn new(
        mut pio: PIO<PIO1>,
        sm0: UninitStateMachine<(PIO1, SM0)>,
        sm1: UninitStateMachine<(PIO1, SM1)>,
        sm2: UninitStateMachine<(PIO1, SM2)>,
        sm3: UninitStateMachine<(PIO1, SM3)>,
        ch_even: Channel<CH1>,
        ch_odd: Channel<CH2>,
    ) -> (Self, PpsIn) {
        use pio_proc::pio_asm;

        // Free-running 1 PPS generator (14 instructions).
        // Preload: high_count -> ISR, default_low -> X, first_delay -> Y.
        // After the initial delay, `set pins, 1` fires on exact `clk_sys`
        // periods of `PULSE_CYCLES + low_count + 4` cycles. When the TX FIFO is
        // empty at `pull noblock`, PIO automatically copies X -> OSR so pulses
        // never drop if Core 0 is delayed.
        let prog = pio_asm!(
            "    pull block",
            "    mov isr, osr",
            "    pull block",
            "    mov x, osr",
            "    pull block",
            "    mov y, osr",
            "init_delay:",
            "    jmp y-- init_delay",
            ".wrap_target",
            "    set pins, 1",
            "    mov y, isr",
            "high_loop:",
            "    jmp y-- high_loop",
            "    set pins, 0",
            "    pull noblock",
            "    mov y, osr",
            "low_loop:",
            "    jmp y-- low_loop",
            ".wrap"
        );

        let installed = pio.install(&prog.program).expect("PIO1 PPS-out program");
        let pps_offset = installed.offset();
        // SAFETY: same PIO block, same instruction memory; both SMs own the program
        // until we drop this struct (never uninstall while running).
        let installed_led = unsafe { installed.share() };

        let (mut sm_pps, _, tx_pps) = PIOBuilder::from_installed_program(installed)
            .set_pins(board::PIN_PPS_OUT, 1)
            .clock_divisor_fixed_point(1, 0)
            .build(sm0);
        sm_pps.set_pindirs([(board::PIN_PPS_OUT, PinDir::Output)]);

        let (mut sm_led, _, tx_led) = PIOBuilder::from_installed_program(installed_led)
            .set_pins(board::PIN_LED2, 1)
            .clock_divisor_fixed_point(1, 0)
            .build(sm1);
        sm_led.set_pindirs([(board::PIN_LED2, PinDir::Output)]);

        // Zero-drift 2-cycle rising-edge counter (11 instructions), run on SM2
        // (starting at +0 `nop`) and SM3 (starting at +1 `wait_low`), enabled
        // on the same `clk_sys` cycle:
        //
        // Every path takes 2 `clk_sys` cycles per X decrement:
        //   - wait_low loop:  jmp x-- (1, -1) + jmp pin (1, wrap)        = 2 cyc, -1
        //   - trigger path:   mov (1) + push (1) + 2×jmp x-- (2, -2)     = 4 cyc, -2
        //   - wait_hi loop:   jmp x-- (1, -1) + jmp pin (1)              = 2 cyc, -1
        //   - falling edge:   jmp x-- (1, -1) + jmp wait_low (1)         = 2 cyc, -1
        //   - X==0 wrap:      `jmp x-- next_label` decrements 0->0xFFFF_FFFF
        //                     and falls through to `next_label` (0 extra cyc).
        //
        // SM3 samples `jmp pin` on odd cycles (1, 3, 5, ...), SM2 on even cycles
        // (2, 4, 6, ...). For every rising edge, `u3 - u2` is 0 or 1, and
        // `c_pio = 2 * u2 + (u3 - u2)` is a 1-`clk_sys`-cycle 32-bit counter
        // locked 1:1 to Core 0's `CYCCNT` forever.
        let cap = pio_asm!(
            "    nop",
            ".wrap_target",
            "wait_low:",
            "    jmp x-- dec_low",
            "dec_low:",
            "    jmp pin trigger",
            ".wrap",
            "trigger:",
            "    mov isr, ~x",
            "    push noblock",
            "    jmp x-- dec_t1",
            "dec_t1:",
            "    jmp x-- wait_hi",
            "wait_hi:",
            "    jmp x-- dec_hi",
            "dec_hi:",
            "    jmp pin wait_hi",
            "    jmp x-- dec_fall",
            "dec_fall:",
            "    jmp wait_low"
        );
        let cap_installed = pio.install(&cap.program).expect("PIO1 PPS-in program");
        let cap_offset = cap_installed.offset();
        // SAFETY: same PIO block; SM2 and SM3 share the read-only program forever.
        let cap_installed_odd = unsafe { cap_installed.share() };

        let (mut sm_even, rx_even, _tx_even) = PIOBuilder::from_installed_program(cap_installed)
            .jmp_pin(board::PIN_SYNC_IN)
            .set_pins(0, 0)
            .clock_divisor_fixed_point(1, 0)
            .build(sm2);
        let (mut sm_odd, rx_odd, _tx_odd) = PIOBuilder::from_installed_program(cap_installed_odd)
            .jmp_pin(board::PIN_SYNC_IN)
            .set_pins(0, 0)
            .clock_divisor_fixed_point(1, 0)
            .build(sm3);

        // Prepare both capture SMs while stopped: X = 0xFFFF_FFFF, SM2 at +0
        // (`nop`), SM3 at +1 (`wait_low`), then enable both atomically from RAM
        // right after reading Core 0's CYCCNT.
        unsafe {
            core::ptr::write_volatile(PIO1_CTRL_CLR, SM23_ENABLE);
            core::ptr::write_volatile(PIO1_CTRL_SET, SM23_RESTART);
        }
        sm_even.exec_instruction(mov_x_ones());
        sm_odd.exec_instruction(mov_x_ones());
        sm_even.exec_instruction(jmp_to(cap_offset));
        sm_odd.exec_instruction(jmp_to(cap_offset + 1));

        // Arm endless write-ring DMA on CH1 (RXF2) and CH2 (RXF3) before starting SM2/SM3.
        let even_base = core::ptr::addr_of!(CAP_RING_EVEN) as u32;
        let odd_base = core::ptr::addr_of!(CAP_RING_ODD) as u32;
        unsafe {
            start_cap_dma(1, PIO1_RXF2_ADDR, even_base, TREQ_SEL_A::PIO1_RX2);
            start_cap_dma(2, PIO1_RXF3_ADDR, odd_base, TREQ_SEL_A::PIO1_RX3);
        }

        let cyccnt_base = cortex_m::interrupt::free(|_| unsafe { start_cap_ram() });

        let pps_in = PpsIn {
            _sm_even: sm_even,
            _sm_odd: sm_odd,
            _rx_even: rx_even,
            _rx_odd: rx_odd,
            _ch_even: ch_even,
            _ch_odd: ch_odd,
            even_base,
            odd_base,
            rd_even: 0,
            rd_odd: 0,
            ring_max: 0,
            cyccnt_base,
            pending_even: None,
            pending_odd: None,
            n_even: 0,
            n_odd: 0,
            n_skew: 0,
        };

        let mut s = Self {
            sm_pps,
            sm_led,
            tx_pps,
            tx_led,
            pps_offset,
            running: false,
            edge_cyccnt: 0,
            edge_tai_sec: 0,
            pending_period: None,
            oe_on: false,
            n_armed: 0,
            n_skip: 0,
        };
        s.force_idle_low();
        (s, pps_in)
    }

    pub fn n_armed(&self) -> u32 {
        self.n_armed
    }

    #[allow(dead_code)]
    pub fn oe_on(&self) -> bool {
        self.oe_on
    }

    /// Stop SM0 and SM1, flush their TX FIFOs, drive both pins low, and reset
    /// their PCs to the top of the output program. Does not touch SM2/SM3.
    fn force_idle_low(&mut self) {
        unsafe {
            core::ptr::write_volatile(PIO1_CTRL_CLR, SM01_ENABLE);
            core::ptr::write_volatile(PIO1_CTRL_SET, SM01_RESTART);
        }
        for _ in 0..4 {
            self.sm_pps.exec_instruction(pull_noblock());
            self.sm_led.exec_instruction(pull_noblock());
        }
        self.sm_pps.exec_instruction(set_pins_low());
        self.sm_led.exec_instruction(set_pins_low());
        self.sm_pps.exec_instruction(jmp_to(self.pps_offset));
        self.sm_led.exec_instruction(jmp_to(self.pps_offset));
        self.running = false;
        self.pending_period = None;
    }

    /// Drop in-flight schedule after a timebase discontinuity (epoch snap).
    pub fn invalidate(&mut self) {
        self.force_idle_low();
    }

    /// Both output TX FIFOs empty.
    fn fifos_empty(&self) -> bool {
        let fstat = unsafe { core::ptr::read_volatile(PIO1_FSTAT) };
        fstat & (0b11 << 24) == (0b11 << 24)
    }

    /// Start or feed the free-running 1 PPS output. Returns `Some(utc_sec)` when
    /// the initial edge is launched or a trimmed next-second period is queued.
    pub fn try_schedule(
        &mut self,
        tb: &Timebase,
        cyccnt: u32,
        buf_oe: &mut impl embedded_hal::digital::OutputPin,
    ) -> Option<u32> {
        if !self.running {
            let (delay0, next0) = tb.cycles_to_next_second();
            let cps = tb.cycles_per_second().max(1);
            let (delay, target_sec) = if delay0 < MIN_DELAY_CYCLES {
                (delay0.saturating_add(cps), next0.wrapping_add(1))
            } else {
                (delay0, next0)
            };
            if delay < MIN_DELAY_CYCLES || delay > u32::MAX as u64 {
                self.n_skip = self.n_skip.wrapping_add(1);
                return None;
            }

            self.force_idle_low();
            // Preload constant pulse length and nominal 1 s fallback low count
            // while both SMs are stopped.
            let _ = self.tx_pps.write(HIGH_COUNT);
            let _ = self.tx_led.write(HIGH_COUNT);
            let _ = self.tx_pps.write(DEFAULT_LOW_COUNT);
            let _ = self.tx_led.write(DEFAULT_LOW_COUNT);

            let target = cyccnt.wrapping_add(delay as u32);
            let armed = cortex_m::interrupt::free(|_| unsafe {
                arm_pps_start_ram(target, MIN_DELAY_CYCLES as u32 / 2)
            });
            let Some(now) = armed else {
                self.force_idle_low();
                self.n_skip = self.n_skip.wrapping_add(1);
                return None;
            };
            record_arm_latency(now.wrapping_sub(cyccnt));

            self.running = true;
            self.edge_cyccnt = target;
            self.edge_tai_sec = target_sec;
            self.pending_period = None;
            self.n_armed = self.n_armed.wrapping_add(1);
            self.n_skip = 0;

            // J2's MCP1416 has no output-enable. This pin is GPI_DRV: low selects
            // the 50 Ω input buffer (U10 gate 1). High selects the Hi-Z buffer
            // (U10 gate 2). `AT+PPSHIZ=1` makes set_low keep the Hi-Z buffer.
            if !self.oe_on {
                let _ = buf_oe.set_low();
                self.oe_on = true;
            }

            return Some(target_sec.saturating_sub(TAI_UTC_OFFSET_S.unsigned_abs()));
        }

        // Advance through any edges whose falling-edge `pull noblock` has
        // definitely already executed.
        let mut advanced = 0u32;
        loop {
            let pull_at = self.edge_cyccnt.wrapping_add(PULSE_CYCLES);
            let since_pull = cyccnt.wrapping_sub(pull_at) as i32;
            if since_pull < PULL_GUARD_CYCLES as i32 {
                break;
            }
            let period = self.pending_period.take().unwrap_or(SYS_HZ as u32);
            self.edge_cyccnt = self.edge_cyccnt.wrapping_add(period);
            self.edge_tai_sec = self.edge_tai_sec.wrapping_add(1);
            self.n_armed = self.n_armed.wrapping_add(1);
            advanced += 1;
            if advanced > 6 {
                // Core 0 stalled long enough to risk a signed CYCCNT wrap at 300 MHz.
                self.invalidate();
                return None;
            }
        }

        if self.pending_period.is_some() {
            return None;
        }

        let pull_at = self.edge_cyccnt.wrapping_add(PULSE_CYCLES);
        let until_pull = pull_at.wrapping_sub(cyccnt) as i32;
        if until_pull < PULL_GUARD_CYCLES as i32 || until_pull > QUEUE_WINDOW_CYCLES as i32 {
            return None;
        }
        if !self.fifos_empty() {
            self.n_skip = self.n_skip.wrapping_add(1);
            return None;
        }

        let target_sec = self.edge_tai_sec.wrapping_add(1);
        let Some(cycles_from_now) = tb.cycles_to_tai_sec(target_sec) else {
            self.invalidate();
            return None;
        };
        let target_next = cyccnt.wrapping_add(cycles_from_now);
        let period = target_next.wrapping_sub(self.edge_cyccnt);
        if period < MIN_PERIOD_CYCLES || period > MAX_PERIOD_CYCLES {
            self.invalidate();
            return None;
        }

        let low_count = period - PULSE_CYCLES - 4;
        unsafe {
            core::ptr::write_volatile(PIO1_TXF0, low_count);
            core::ptr::write_volatile(PIO1_TXF1, low_count);
        }
        self.pending_period = Some(period);
        self.n_skip = 0;

        Some(target_sec.saturating_sub(TAI_UTC_OFFSET_S.unsigned_abs()))
    }
}

/// Read CYCCNT and atomically enable SM2 + SM3 in one store so both capture
/// counters start on the exact same `clk_sys` cycle with a known `CYCCNT` origin.
#[cfg_attr(not(feature = "psram-tables"), link_section = ".data.ramfunc")]
#[cfg_attr(feature = "psram-tables", link_section = ".sram_text")]
#[inline(never)]
unsafe extern "C" fn start_cap_ram() -> u32 {
    let c0 = core::ptr::read_volatile(0xE000_1004 as *const u32);
    core::ptr::write_volatile(PIO1_CTRL_SET, SM23_ENABLE);
    c0
}

/// Read CYCCNT, push the initial delay word to SM0 and SM1, and atomically
/// enable both SMs. RAM-resident; calls nothing. After this initial launch,
/// SM0/SM1 free-run in hardware without further CPU-timing dependence.
#[cfg_attr(not(feature = "psram-tables"), link_section = ".data.ramfunc")]
#[cfg_attr(feature = "psram-tables", link_section = ".sram_text")]
#[inline(never)]
unsafe fn arm_pps_start_ram(target: u32, min_cycles: u32) -> Option<u32> {
    let now = core::ptr::read_volatile(0xE000_1004 as *const u32);
    let d = target.wrapping_sub(now);
    if d < min_cycles || d > 0x8000_0000 {
        return None;
    }
    // 6 setup instructions + (init_delay + 1) = d cycles before `set pins, 1`.
    let init_delay = d.saturating_sub(7);
    core::ptr::write_volatile(PIO1_TXF0, init_delay);
    core::ptr::write_volatile(PIO1_TXF1, init_delay);
    core::ptr::write_volatile(PIO1_CTRL_SET, SM01_ENABLE);
    Some(now)
}

/// Last [`ARM_LAT_N`] initial-arm latencies in sysclk cycles (Core 0 only).
const ARM_LAT_N: usize = 64;
static mut ARM_LAT: [u32; ARM_LAT_N] = [0; ARM_LAT_N];
static mut ARM_LAT_IDX: usize = 0;
static mut ARM_LAT_FILL: usize = 0;

fn record_arm_latency(c: u32) {
    unsafe {
        let ring = &mut *core::ptr::addr_of_mut!(ARM_LAT);
        ring[ARM_LAT_IDX] = c;
        ARM_LAT_IDX = (ARM_LAT_IDX + 1) % ARM_LAT_N;
        ARM_LAT_FILL = (ARM_LAT_FILL + 1).min(ARM_LAT_N);
    }
}

/// `(min, median, max, n)` of recorded initial-arm latencies, in sysclk cycles.
#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
pub fn arm_latency_stats() -> Option<(u32, u32, u32, usize)> {
    let mut v = [0u32; ARM_LAT_N];
    let n = unsafe { ARM_LAT_FILL };
    if n == 0 {
        return None;
    }
    let ring = unsafe { &*core::ptr::addr_of!(ARM_LAT) };
    v[..n].copy_from_slice(&ring[..n]);
    let v = &mut v[..n];
    v.sort_unstable();
    Some((v[0], v[n / 2], v[n - 1], n))
}

/// Dual-interleaved GPIO26 rising-edge latch (PIO1 SM2 + SM3 + DMA CH1/CH2).
///
/// Resolution is 1 `clk_sys` cycle (6.67 ns at 150 MHz, 3.33 ns at 300 MHz),
/// locked 1:1 to Core 0 `CYCCNT`. Each SM feeds a 128-word endless DMA ring
/// (127 unread entries max).
#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
pub struct PpsIn {
    _sm_even: StateMachine<(PIO1, SM2), Stopped>,
    _sm_odd: StateMachine<(PIO1, SM3), Stopped>,
    _rx_even: Rx<(PIO1, SM2)>,
    _rx_odd: Rx<(PIO1, SM3)>,
    _ch_even: Channel<CH1>,
    _ch_odd: Channel<CH2>,
    even_base: u32,
    odd_base: u32,
    rd_even: usize,
    rd_odd: usize,
    ring_max: u16,
    cyccnt_base: u32,
    pending_even: Option<u32>,
    pending_odd: Option<u32>,
    n_even: u32,
    n_odd: u32,
    n_skew: u32,
}

#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
impl PpsIn {
    #[inline]
    fn read_even(&mut self) -> Option<u32> {
        let wr = cap_dma_wr_idx(1, self.even_base);
        let avail = wr.wrapping_sub(self.rd_even) & CAP_RING_MASK;
        if avail == 0 {
            return None;
        }
        if (avail as u16) > self.ring_max {
            self.ring_max = avail as u16;
        }
        fence(Ordering::Acquire);
        let word = unsafe { core::ptr::read_volatile(&(*core::ptr::addr_of!(CAP_RING_EVEN)).0[self.rd_even]) };
        self.rd_even = (self.rd_even + 1) & CAP_RING_MASK;
        Some(word)
    }

    #[inline]
    fn read_odd(&mut self) -> Option<u32> {
        let wr = cap_dma_wr_idx(2, self.odd_base);
        let avail = wr.wrapping_sub(self.rd_odd) & CAP_RING_MASK;
        if avail == 0 {
            return None;
        }
        if (avail as u16) > self.ring_max {
            self.ring_max = avail as u16;
        }
        fence(Ordering::Acquire);
        let word = unsafe { core::ptr::read_volatile(&(*core::ptr::addr_of!(CAP_RING_ODD)).0[self.rd_odd]) };
        self.rd_odd = (self.rd_odd + 1) & CAP_RING_MASK;
        Some(word)
    }

    /// Drop latched words from both DMA rings by snapping read indices to the
    /// current DMA write pointers. Call when arming PPSDIFF so stale edges are
    /// ignored.
    pub fn drain(&mut self) {
        self.pending_even = None;
        self.pending_odd = None;
        self.rd_even = cap_dma_wr_idx(1, self.even_base);
        self.rd_odd = cap_dma_wr_idx(2, self.odd_base);
        self.ring_max = 0;
    }

    /// Pop the oldest paired rising edge as a Core 0 `CYCCNT` timestamp.
    ///
    /// SM3 checks the pin on odd cycles and SM2 on even cycles, so a clean edge
    /// yields `u3 - u2 ∈ {0, 1}`. If a 1-cycle glitch or mid-edge drain leaves
    /// an orphan in one ring, the older word is discarded to re-align pairing.
    pub fn pop_edge_cyccnt(&mut self) -> Option<u32> {
        for _ in 0..8 {
            if self.pending_even.is_none() {
                self.pending_even = self.read_even();
            }
            if self.pending_odd.is_none() {
                self.pending_odd = self.read_odd();
            }
            // If one SM just latched the edge, the partner is 1 clk_sys cycle
            // (+ DMA bus beat) behind — spin briefly so we pair on this call.
            if self.pending_even.is_some() != self.pending_odd.is_some() {
                for _ in 0..16 {
                    if self.pending_even.is_none() {
                        self.pending_even = self.read_even();
                    }
                    if self.pending_odd.is_none() {
                        self.pending_odd = self.read_odd();
                    }
                    if self.pending_even.is_some() && self.pending_odd.is_some() {
                        break;
                    }
                }
            }
            let (Some(u2), Some(u3)) = (self.pending_even, self.pending_odd) else {
                return None;
            };
            let d = u3.wrapping_sub(u2) as i32;
            if d == 0 || d == 1 {
                self.pending_even = None;
                self.pending_odd = None;
                if d == 0 {
                    self.n_even = self.n_even.wrapping_add(1);
                } else {
                    self.n_odd = self.n_odd.wrapping_add(1);
                }
                let c_pio = u2.wrapping_mul(2).wrapping_add(d as u32);
                return Some(self.cyccnt_base.wrapping_add(c_pio));
            } else if d < 0 {
                // `u3` is older than `u2` (orphan in odd ring).
                self.pending_odd = None;
                self.n_skew = self.n_skew.wrapping_add(1);
            } else {
                // `u2` is older than `u3` (orphan in even ring).
                self.pending_even = None;
                self.n_skew = self.n_skew.wrapping_add(1);
            }
        }
        None
    }

    /// `(n_even, n_odd, n_skew)` edge-pairing diagnostics for `AT+PPSJIT?`.
    pub fn pairing_stats(&self) -> (u32, u32, u32) {
        (self.n_even, self.n_odd, self.n_skew)
    }

    /// Peak unread depth observed in either 128-word DMA ring since last drain.
    pub fn ring_max(&self) -> u16 {
        self.ring_max
    }
}
