//! PIO 1 PPS output, status LED, and PPS-input capture.
//!
//! - **SM0** → GPIO29 (`PIN_PPS_OUT` → MCP1416 → J2)
//! - **SM1** → GPIO24 (`PIN_LED2`, D3)
//! - **SM2** → free-running down-counter. On a rising edge of GPIO26
//!   (`PIN_SYNC_IN`, J3) it pushes X into the RX FIFO. The pin stays SIO;
//!   `jmp pin` reads the pad input synchronizer and does not take FUNCSEL.
//!
//! SM0 and SM1 run the same program and receive the same `(delay, pulse)` pair
//! so the LED is a true mirror of the PPS high phase — no software timers.
//!
//! Only **one** output edge may be in flight (busy gate). After an epoch snap,
//! [`PpsOut::invalidate`] restarts SM0 and SM1. It does not touch SM2.
//!
//! GPIO19 is PSRAM CS. Do not claim it here. PIO0 SM0/SM1 are the ADC.

use pio::{Instruction, InstructionOperands, MovDestination, MovOperation, MovSource};
use rp235x_hal::pac::PIO1;
use rp235x_hal::pio::{
    PIOBuilder, PinDir, Running, Rx, StateMachine, Tx, UninitStateMachine, PIO, SM0, SM1, SM2,
};

use crate::board;
use crate::timebase::{Timebase, SYS_HZ, TAI_UTC_OFFSET_S};

/// High time of the PPS / LED pulse (milliseconds).
pub const PULSE_MS: u32 = 100;

/// Sysclk cycles for the high phase.
pub const PULSE_CYCLES: u32 = (SYS_HZ as u32 / 1000) * PULSE_MS; // 15_000_000 @ 150 MHz

/// Do not arm an edge closer than this (cycles).
const MIN_DELAY_CYCLES: u64 = SYS_HZ / 1_500; // ~667 µs

/// Margin after pulse before allowing another arm (cycles).
const ARM_COOLDOWN_CYCLES: u64 = SYS_HZ / 750; // ~1.3 ms

/// One count is two sysclk cycles (13.3 ns at 150 MHz). Reject a latch older
/// than one second so [`crate::timebase::Timebase::stamp_at_cyccnt`] is not
/// handed a stale CYCCNT (it returns "now" past that).
#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
const MAX_EDGE_COUNTS: u32 = (crate::timebase::SYS_HZ / 2) as u32;

/// `mov x, ~null` → X = 0xFFFF_FFFF. No side-set: SM2's program has none,
/// and [`StateMachine::exec_instruction`] encodes with that side-set.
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

#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
fn mov_isr_x() -> Instruction {
    Instruction {
        operands: InstructionOperands::MOV {
            destination: MovDestination::ISR,
            op: MovOperation::None,
            source: MovSource::X,
        },
        delay: 0,
        side_set: None,
    }
}

#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
fn push_noblock() -> Instruction {
    Instruction {
        operands: InstructionOperands::PUSH {
            if_full: false,
            block: false,
        },
        delay: 0,
        side_set: None,
    }
}

/// Dual-pin PPS driver (GPIO29 + GPIO24).
pub struct PpsOut {
    sm_pps: StateMachine<(PIO1, SM0), Running>,
    sm_led: StateMachine<(PIO1, SM1), Running>,
    tx_pps: Tx<(PIO1, SM0)>,
    tx_led: Tx<(PIO1, SM1)>,
    /// TAI second of the armed edge (None = none pending).
    armed_tai_sec: Option<u32>,
    /// CYCCNT when in-flight delay+pulse is fully complete.
    busy_until_cyccnt: Option<u32>,
    oe_on: bool,
    n_armed: u32,
    /// Consecutive failed arm attempts (diagnostic).
    pub n_skip: u32,
}

impl PpsOut {
    /// Install the output program on SM0 (PPS) and SM1 (LED), and the input
    /// capture program on SM2. Output pins must already be `FunctionPio1`.
    /// GPIO26 stays an SIO input.
    pub fn new(
        mut pio: PIO<PIO1>,
        sm0: UninitStateMachine<(PIO1, SM0)>,
        sm1: UninitStateMachine<(PIO1, SM1)>,
        sm2: UninitStateMachine<(PIO1, SM2)>,
    ) -> (Self, PpsIn) {
        use pio_proc::pio_asm;

        let prog = pio_asm!(
            ".wrap_target",
            "    pull block",
            "    mov x, osr",
            "delay:",
            "    jmp x-- delay",
            "    set pins, 1",
            "    pull block",
            "    mov x, osr",
            "high:",
            "    jmp x-- high",
            "    set pins, 0",
            ".wrap"
        );

        let installed = pio.install(&prog.program).unwrap();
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

        let sm_pps = sm_pps.start();
        let sm_led = sm_led.start();

        // Free-running down-counter. Every steady path is 2 cycles and
        // decrements X once. On the rising edge, `mov`/`push` insert two
        // cycles with no decrement (fixed bias, absorbed in the station offset).
        //
        // `jmp x--` always decrements, including from 0, and the branch is
        // not taken when X was 0. That fall-through happens once per 2^32
        // counts (~57 s). Each one is followed by `jmp reload` so it cannot
        // land on the snapshot and push a false edge. The reload writes
        // 0xFFFF_FFFF, which is the value the decrement already wrapped to.
        //
        // No `.side_set`: exec'd sample instructions share this encoding.
        let cap = pio_asm!(
            ".wrap_target",
            "low:",
            "    jmp pin, rise",
            "    jmp x-- low",
            "    jmp reload",
            "rise:",
            "    mov isr, x",
            "    push noblock",
            "high:",
            "    jmp pin, high_dec",
            "    jmp x-- low",
            "    jmp reload",
            "high_dec:",
            "    jmp x-- high",
            "    jmp reload",
            "reload:",
            "    mov x, ~null",
            "    jmp low",
            ".wrap"
        );
        let cap_installed = pio.install(&cap.program).expect("PIO1 PPS-in program");
        // set_count 0: this SM never drives pins (ADC and PPS out own theirs).
        let (mut sm_cap, rx, _tx) = PIOBuilder::from_installed_program(cap_installed)
            .jmp_pin(board::PIN_SYNC_IN)
            .set_pins(0, 0)
            .clock_divisor_fixed_point(1, 0)
            .build(sm2);
        // Load X before start. INSTR executes while the SM is stopped, and
        // the PC stays on `low` (build already jumped there).
        sm_cap.exec_instruction(mov_x_ones());
        let sm_cap = sm_cap.start();
        let pps_in = PpsIn { sm: sm_cap, rx };

        // Idle low on both pins.
        let mut s = Self {
            sm_pps,
            sm_led,
            tx_pps,
            tx_led,
            armed_tai_sec: None,
            busy_until_cyccnt: None,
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

    fn is_busy(&self, cyccnt: u32) -> bool {
        match self.busy_until_cyccnt {
            None => false,
            Some(until) => {
                let remain = until.wrapping_sub(cyccnt);
                remain > 0 && remain < (3 * SYS_HZ as u32)
            }
        }
    }

    /// Restart both SMs and drive pins low (1-cycle high is skipped → set 0).
    fn force_idle_low(&mut self) {
        self.sm_pps.restart();
        self.sm_led.restart();
        // delay=2, pulse=1 → brief high then low, settles low.
        let _ = self.tx_pps.write(2);
        let _ = self.tx_pps.write(1);
        let _ = self.tx_led.write(2);
        let _ = self.tx_led.write(1);
        self.busy_until_cyccnt = None;
        self.armed_tai_sec = None;
    }

    /// Drop in-flight schedule after a timebase discontinuity (epoch snap).
    pub fn invalidate(&mut self) {
        self.force_idle_low();
    }

    /// Both TX FIFOs empty (each SM is parked on `pull block`).
    fn fifos_empty(&self) -> bool {
        let fstat = unsafe { core::ptr::read_volatile(PIO1_FSTAT) };
        fstat & (0b11 << 24) == (0b11 << 24)
    }

    #[allow(dead_code)]
    fn write_pair(&mut self, delay: u32, pulse: u32) -> bool {
        // Both FIFOs must accept both words or we risk desync.
        if self.tx_pps.is_full() || self.tx_led.is_full() {
            return false;
        }
        if !self.tx_pps.write(delay) {
            return false;
        }
        if !self.tx_led.write(delay) {
            // Best effort: SM0 has delay only — push short pulse to free SM0.
            let _ = self.tx_pps.write(1);
            return false;
        }
        if !self.tx_pps.write(pulse) {
            let _ = self.tx_led.write(1);
            return false;
        }
        if !self.tx_led.write(pulse) {
            // SM0 has full pair; SM1 missing pulse — short pulse for LED.
            let _ = self.tx_led.write(1);
            return false;
        }
        true
    }

    /// Arm the next second edge when idle. Returns `Some(utc_sec)` on success.
    pub fn try_schedule(
        &mut self,
        tb: &Timebase,
        cyccnt: u32,
        buf_oe: &mut impl embedded_hal::digital::OutputPin,
    ) -> Option<u32> {
        if self.is_busy(cyccnt) {
            self.n_skip = self.n_skip.wrapping_add(1);
            return None;
        }

        let (delay0, next0) = tb.cycles_to_next_second();
        let cps = tb.cycles_per_second().max(1);

        if let Some(armed) = self.armed_tai_sec {
            let behind = next0.wrapping_sub(armed);
            if behind > 1 && behind < (u32::MAX / 2) {
                self.armed_tai_sec = None;
            }
        }

        let (delay, target_sec) = if delay0 < MIN_DELAY_CYCLES {
            (delay0.saturating_add(cps), next0.wrapping_add(1))
        } else {
            (delay0, next0)
        };

        if self.armed_tai_sec == Some(target_sec) {
            return None;
        }

        if delay < MIN_DELAY_CYCLES || delay > u32::MAX as u64 {
            self.n_skip = self.n_skip.wrapping_add(1);
            return None;
        }

        // `delay` counts from `cyccnt`, read by the caller before the timebase
        // sync, the 128-bit divide above and these checks, all flash code with
        // interrupts on. Writing it as-is put the edge late by however long
        // that took. Pass the edge as an absolute CYCCNT instead and let a
        // RAM-resident routine turn it into a delay at the FIFO write.
        if !self.fifos_empty() {
            self.n_skip = self.n_skip.wrapping_add(1);
            return None;
        }
        let target = cyccnt.wrapping_add(delay as u32);
        let armed = cortex_m::interrupt::free(|_| unsafe {
            arm_pps_ram(target, PULSE_CYCLES, MIN_DELAY_CYCLES as u32 / 2)
        });
        let Some(now) = armed else {
            self.n_skip = self.n_skip.wrapping_add(1);
            return None;
        };
        record_arm_latency(now.wrapping_sub(cyccnt));

        let total = delay
            .saturating_add(PULSE_CYCLES as u64)
            .saturating_add(ARM_COOLDOWN_CYCLES);
        self.busy_until_cyccnt = Some(cyccnt.wrapping_add(total.min(u32::MAX as u64) as u32));
        self.armed_tai_sec = Some(target_sec);
        self.n_armed = self.n_armed.wrapping_add(1);
        self.n_skip = 0;

        // J2's MCP1416 has no output-enable. This pin is GPI_DRV: low selects
        // the 50 Ω input buffer (U10 gate 1). High selects the Hi-Z buffer
        // (U10 gate 2). `AT+PPSHIZ=1` makes set_low keep the Hi-Z buffer.
        if !self.oe_on {
            let _ = buf_oe.set_low();
            self.oe_on = true;
        }

        Some(target_sec.saturating_sub(TAI_UTC_OFFSET_S.unsigned_abs()))
    }
}

const PIO1_FSTAT: *const u32 = 0x5030_0004 as *const u32;
const PIO1_TXF0: *mut u32 = 0x5030_0010 as *mut u32;
const PIO1_TXF1: *mut u32 = 0x5030_0014 as *mut u32;

/// Read CYCCNT and write the PPS (SM0) and LED (SM1) delay and pulse words,
/// with the delay measured from that read. `None` (nothing written) if the
/// edge is closer than `min_cycles` or already past. RAM-resident; calls
/// nothing. The SM picks up the word a fixed few cycles after the write.
#[cfg_attr(not(feature = "psram-tables"), link_section = ".data.ramfunc")]
#[cfg_attr(feature = "psram-tables", link_section = ".sram_text")]
#[inline(never)]
unsafe fn arm_pps_ram(target: u32, pulse: u32, min_cycles: u32) -> Option<u32> {
    let now = core::ptr::read_volatile(0xE000_1004 as *const u32);
    let d = target.wrapping_sub(now);
    if d < min_cycles || d > 0x8000_0000 {
        return None;
    }
    core::ptr::write_volatile(PIO1_TXF0, d);
    core::ptr::write_volatile(PIO1_TXF1, d);
    core::ptr::write_volatile(PIO1_TXF0, pulse);
    core::ptr::write_volatile(PIO1_TXF1, pulse);
    Some(now)
}

/// Last [`ARM_LAT_N`] arm latencies in sysclk cycles: CYCCNT at the FIFO
/// write minus the CYCCNT the delay was computed from. That is how late
/// each edge would have been with the old write. Core 0 only.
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

/// `(min, median, max, n)` of the recorded arm latencies, in sysclk cycles.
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

/// PIO1 SM2 `INSTR` (PIO1 base 0x5030_0000, SMx_INSTR = 0x0d8 + 0x18 * x).
/// The SM's `ADDR` register is the word before it.
const PIO1_SM2_INSTR: *mut u32 = 0x5030_0108 as *mut u32;
/// `mov isr, x` and `push noblock`, as [`mov_isr_x`] / [`push_noblock`] encode.
const MOV_ISR_X: u16 = 0xa0c1;
const PUSH_NOBLOCK: u16 = 0x8000;

/// Read CYCCNT, then issue `mov` and `push` to the state machine, with no
/// flash fetch in between. Returns the CYCCNT read. RAM-resident; it calls
/// nothing.
#[cfg_attr(not(feature = "psram-tables"), link_section = ".data.ramfunc")]
#[cfg_attr(feature = "psram-tables", link_section = ".sram_text")]
#[inline(never)]
unsafe extern "C" fn sample_x_ram(instr: *mut u32, mov: u32, push: u32) -> u32 {
    let c0 = core::ptr::read_volatile(0xE000_1004 as *const u32);
    core::ptr::write_volatile(instr, mov);
    // Device read as a fence: the `mov` has executed before the `push`.
    let _ = core::ptr::read_volatile(instr.sub(1));
    core::ptr::write_volatile(instr, push);
    let _ = core::ptr::read_volatile(instr.sub(1));
    c0
}

/// GPIO26 rising-edge latch (PIO1 SM2). The counter runs from boot. `AT+PPSDIFF`
/// only decides whether main reads the FIFO.
///
/// Resolution is 2 sysclk cycles. Correlating X with CYCCNT stalls the SM for
/// two instructions and skips about one decrement. That error is a few cycles,
/// fixed for the edge being stamped, and does not accumulate: the next edge
/// and the next sample are both on the post-stall counter. Do not sample on
/// the empty-FIFO path — that would stall the counter on every poll.
#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
pub struct PpsIn {
    sm: StateMachine<(PIO1, SM2), Running>,
    rx: Rx<(PIO1, SM2)>,
}

#[cfg_attr(not(feature = "usb-cdc"), allow(dead_code))]
impl PpsIn {
    /// Drop latched words. Call when arming PPSDIFF so a stale push is not
    /// the first edge.
    pub fn drain(&mut self) {
        for _ in 0..8 {
            if self.rx.read().is_none() {
                break;
            }
        }
    }

    /// Oldest latched X, if the RX FIFO has one. One word per call so a
    /// 1 Hz edge queued behind a bounce is not thrown away.
    pub fn pop(&mut self) -> Option<u32> {
        self.rx.read()
    }

    /// One (CYCCNT, X) pair taken as close together as the method allows.
    ///
    /// `ram = true` reads CYCCNT and issues the `mov isr, x` from a
    /// RAM-resident routine, so no flash fetch can land between the two.
    /// `ram = false` goes through the HAL and is kept for `AT+PPSJIT?`: running from
    /// flash, an XIP miss between the CYCCNT read and the `mov` (about 0.7 µs) makes
    /// the edge look early.
    fn sample(&mut self, ram: bool) -> Option<(u32, u32)> {
        let c0 = if ram {
            unsafe { sample_x_ram(PIO1_SM2_INSTR, MOV_ISR_X as u32, PUSH_NOBLOCK as u32) }
        } else {
            let c0 = crate::timebase::cyccnt();
            // A non-stalling INSTR write completes before the CPU continues.
            // The address read is a device-memory fence so the `mov` is in
            // the ISR before the `push` is issued.
            self.sm.exec_instruction(mov_isr_x());
            let _ = self.sm.instruction_address();
            self.sm.exec_instruction(push_noblock());
            let _ = self.sm.instruction_address();
            c0
        };
        for _ in 0..32 {
            if let Some(w) = self.rx.read() {
                return Some((c0, w));
            }
        }
        None
    }

    /// `AT+PPSJIT?`: spread of the CYCCNT-to-X correlation, in sysclk cycles.
    ///
    /// Takes `n` samples with the XIP cache evicted before each one (as it is
    /// when the real once-a-second sample runs) and returns
    /// `(min, median, max)` of the change in `c0 + 2*x` from one sample to
    /// the next. A perfect correlation gives one constant (the few cycles
    /// each sample stalls the counter); the spread is the stamp error.
    /// Each sample perturbs the edge counter by about one count.
    pub fn correlation_jitter(&mut self, ram: bool, n: usize) -> Option<(i32, i32, i32)> {
        let mut d = [0i32; 64];
        let n = n.min(d.len());
        let mut prev: Option<u32> = None;
        let mut k = 0usize;
        for _ in 0..=n {
            // Touch 32 KiB of flash, one read per 8-byte cache line.
            let mut a = 0x1000_0000usize;
            while a < 0x1000_8000 {
                let _ = unsafe { core::ptr::read_volatile(a as *const u8) };
                a += 8;
            }
            let v = critical_section::with(|_| {
                while self.rx.read().is_some() {}
                self.sample(ram)
            })?;
            let key = v.0.wrapping_add(v.1.wrapping_mul(2));
            if let Some(p) = prev {
                if k < n {
                    d[k] = key.wrapping_sub(p) as i32;
                    k += 1;
                }
            }
            prev = Some(key);
        }
        let d = &mut d[..k];
        if d.is_empty() {
            return None;
        }
        d.sort_unstable();
        Some((d[0], d[d.len() / 2], d[d.len() - 1]))
    }

    /// CYCCNT at the pin sample that produced `x_edge`.
    ///
    /// X decreases with time, so `x_edge - x_now` is the number of 2-cycle
    /// counts since the snapshot. The rise path spends two extra cycles
    /// without a decrement; that constant sits in the station offset.
    pub fn edge_cyccnt(&mut self, x_edge: u32) -> Option<u32> {
        critical_section::with(|_| {
            // Words already queued are bounces (or a second edge if main
            // stalled for more than a second). They must not sit ahead of
            // the sample push. Bounded so a noisy pin cannot spin here.
            for _ in 0..8 {
                if self.rx.read().is_none() {
                    break;
                }
            }
            let (c0, x_now) = self.sample(true)?;
            // A rise in this window queues behind the sample. Drop it.
            let _ = self.rx.read();
            let counts = x_edge.wrapping_sub(x_now);
            if counts > MAX_EDGE_COUNTS {
                return None;
            }
            let cycles = counts.wrapping_mul(2);
            Some(c0.wrapping_sub(cycles))
        })
    }
}
