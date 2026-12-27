//! Single USB-CDC-ACM: **AT + unsolicited log on one port**.
//!
//! # Host port map
//!
//! | Setup | Device node |
//! |-------|-------------|
//! | Debugprobe + BPSTuner | probe = `ttyACM0`, **gadget** = `ttyACM1` |
//! | BPSTuner only | **gadget** = `ttyACM0` |
//!
//! VID:PID `2e8a:000a`, product `BPSTuner`.
//!
//! # Protocol
//!
//! - **Host → device:** AT lines (`CR` / `CRLF`).
//! - **Device → host:** AT replies (`OK` / `ERROR` / `+…`) and unsolicited
//!   log lines (`\r\n`-terminated). Mute logs with `AT+LOG=0`.
//!
//! AT replies use a **priority** TX ring so they are not stuck behind a full
//! log backlog.
//!
//! # Pump policy
//!
//! | Context | Work |
//! |---------|------|
//! | **USB IRQ** | `poll` + 1 TX packet + light AT RX (keeps line alive mid-capture). |
//! | **Main [`service`]** | Mask IRQ → full poll / drain / AT (idle only). |
//!
//! Call [`service`] / [`idle_ms`] between bootstrap capture/detect.

#![cfg(feature = "usb-cdc")]

use core::cell::RefCell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use cortex_m::peripheral::NVIC;
use critical_section::Mutex;
use heapless::{Deque, String};
use rp235x_hal as hal;
use rp235x_hal::pac::interrupt;
use rp235x_hal::usb::UsbBus;
use usb_device::{
    class_prelude::UsbBusAllocator,
    prelude::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbDeviceState, UsbVidPid},
};
use usbd_serial::SerialPort;

const LOG_CAP: usize = 2_048;
const AT_TX_CAP: usize = 384;
pub const CMD_LINE_CAP: usize = 96;
const AT_Q_CAP: usize = 4;

const PKT_MAX: usize = 63;
const PKTS_MAIN: usize = 24;

const USB_VID: u16 = 0x2e8a;
const USB_PID: u16 = 0x000a;

const ST_DEFAULT: u8 = 0;
const ST_ADDRESSED: u8 = 1;
const ST_CONFIGURED: u8 = 2;
const ST_SUSPEND: u8 = 3;
const ST_NONE: u8 = 0xFF;

/// Unsolicited log (drop-oldest).
static LOG_RING: Mutex<RefCell<Deque<u8, LOG_CAP>>> = Mutex::new(RefCell::new(Deque::new()));
/// AT replies — drained **before** log.
static AT_TX: Mutex<RefCell<Deque<u8, AT_TX_CAP>>> = Mutex::new(RefCell::new(Deque::new()));
static AT_Q: Mutex<RefCell<Deque<String<CMD_LINE_CAP>, AT_Q_CAP>>> =
    Mutex::new(RefCell::new(Deque::new()));

struct UsbHolder {
    allocator: UsbBusAllocator<UsbBus>,
}

static mut USB_HOLDER: Option<UsbHolder> = None;
static USB: Mutex<RefCell<Option<UsbStack>>> = Mutex::new(RefCell::new(None));
static USB_IRQ_READY: AtomicBool = AtomicBool::new(false);
static CONFIGURED: AtomicBool = AtomicBool::new(false);
static LAST_STATE: AtomicU8 = AtomicU8::new(ST_NONE);

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Unsolicited log line. No-op when `AT+LOG=0`.
pub fn log_write(s: &str) {
    if crate::at_cmd::log_level() == 0 {
        return;
    }
    push_ring(&LOG_RING, s.as_bytes());
    push_ring(&LOG_RING, b"\r\n");
}

/// Log not gated by `AT+LOG` (banner, USB state).
pub fn log_always(s: &str) {
    push_ring(&LOG_RING, s.as_bytes());
    push_ring(&LOG_RING, b"\r\n");
}

pub fn log_fmt(args: core::fmt::Arguments<'_>) {
    let mut buf: String<384> = String::new();
    let _ = write!(&mut buf, "{args}");
    log_write(buf.as_str());
}

#[cfg(feature = "bps-track")]
pub fn log_always_fmt(args: core::fmt::Arguments<'_>) {
    let mut buf: String<384> = String::new();
    let _ = write!(&mut buf, "{args}");
    log_always(buf.as_str());
}

/// Bytes waiting in the unsolicited log ring. The ring drops oldest past [`LOG_CAP`].
#[cfg(feature = "bps-track")]
pub fn log_pending() -> usize {
    critical_section::with(|cs| LOG_RING.borrow_ref(cs).len())
}

/// Queue AT response (priority TX).
pub fn respond(line: &str) {
    push_ring(&AT_TX, line.as_bytes());
    if !line.ends_with('\n') {
        push_ring(&AT_TX, b"\r\n");
    }
}

#[cfg(feature = "bps-track")]
pub fn respond_ok() {
    respond("OK");
}

#[cfg(feature = "bps-track")]
pub fn respond_error() {
    respond("ERROR");
}

pub fn respond_ok_with(body: &str) {
    if !body.is_empty() {
        push_ring(&AT_TX, body.as_bytes());
        if !body.ends_with('\n') {
            push_ring(&AT_TX, b"\r\n");
        }
    }
    push_ring(&AT_TX, b"OK\r\n");
}

#[cfg(feature = "bps-track")]
pub fn take_line() -> Option<String<CMD_LINE_CAP>> {
    critical_section::with(|cs| AT_Q.borrow_ref_mut(cs).pop_front())
}

pub fn is_configured() -> bool {
    CONFIGURED.load(Ordering::Relaxed)
}

/// Idle USB pump (exclusive poll).
pub fn service() {
    if !USB_IRQ_READY.load(Ordering::Acquire) {
        return;
    }
    NVIC::mask(hal::pac::Interrupt::USBCTRL_IRQ);
    critical_section::with(|cs| {
        if let Some(u) = USB.borrow_ref_mut(cs).as_mut() {
            u.service_main();
        }
    });
    unsafe {
        NVIC::unmask(hal::pac::Interrupt::USBCTRL_IRQ);
    }
}

pub fn idle_ms(delay: &mut cortex_m::delay::Delay, ms: u32) {
    for _ in 0..ms {
        service();
        delay.delay_ms(1);
    }
}

pub fn spin_ms(delay: &mut cortex_m::delay::Delay, ms: u32) {
    idle_ms(delay, ms);
}

// ---------------------------------------------------------------------------
// Rings
// ---------------------------------------------------------------------------

fn push_ring<const N: usize>(ring: &Mutex<RefCell<Deque<u8, N>>>, data: &[u8]) {
    critical_section::with(|cs| {
        let mut q = ring.borrow_ref_mut(cs);
        for &b in data {
            if q.is_full() {
                let _ = q.pop_front();
            }
            let _ = q.push_back(b);
        }
    });
}

fn pop_ring<const N: usize>(ring: &Mutex<RefCell<Deque<u8, N>>>, out: &mut [u8]) -> usize {
    critical_section::with(|cs| {
        let mut q = ring.borrow_ref_mut(cs);
        let mut n = 0usize;
        while n < out.len() {
            match q.pop_front() {
                Some(b) => {
                    out[n] = b;
                    n += 1;
                }
                None => break,
            }
        }
        n
    })
}

fn push_front_ring<const N: usize>(ring: &Mutex<RefCell<Deque<u8, N>>>, bytes: &[u8]) {
    critical_section::with(|cs| {
        let mut q = ring.borrow_ref_mut(cs);
        for &b in bytes.iter().rev() {
            if q.is_full() {
                break;
            }
            let _ = q.push_front(b);
        }
    });
}

fn push_at_line(line: String<CMD_LINE_CAP>) {
    critical_section::with(|cs| {
        let mut q = AT_Q.borrow_ref_mut(cs);
        if q.is_full() {
            let _ = q.pop_front();
        }
        let _ = q.push_back(line);
    });
}

fn state_tag(st: UsbDeviceState) -> u8 {
    match st {
        UsbDeviceState::Default => ST_DEFAULT,
        UsbDeviceState::Addressed => ST_ADDRESSED,
        UsbDeviceState::Configured => ST_CONFIGURED,
        UsbDeviceState::Suspend => ST_SUSPEND,
    }
}

// ---------------------------------------------------------------------------
// Stack
// ---------------------------------------------------------------------------

struct UsbStack {
    device: UsbDevice<'static, UsbBus>,
    serial: SerialPort<'static, UsbBus>,
    line: String<CMD_LINE_CAP>,
    was_open: bool,
}

impl UsbStack {
    fn build(
        usb: hal::pac::USB,
        usb_dpram: hal::pac::USB_DPRAM,
        usb_clock: hal::clocks::UsbClock,
        resets: &mut hal::pac::RESETS,
    ) -> Self {
        let bus = UsbBus::new(usb, usb_dpram, usb_clock, true, resets);
        let allocator = UsbBusAllocator::new(bus);

        unsafe {
            USB_HOLDER = Some(UsbHolder { allocator });
        }
        let alloc: &'static UsbBusAllocator<UsbBus> = unsafe {
            &(*core::ptr::addr_of!(USB_HOLDER))
                .as_ref()
                .unwrap()
                .allocator
        };

        let serial = SerialPort::new(alloc);

        // Serial string = RP2350 chip_info (same as ATI SN:). Call
        // board::init_chip_serial() before usb_io::init.
        let device = UsbDeviceBuilder::new(alloc, UsbVidPid(USB_VID, USB_PID))
            .strings(&[StringDescriptors::default()
                .manufacturer("BPSTuner")
                .product("BPSTuner")
                .serial_number(crate::board::chip_serial())])
            .expect("USB strings")
            .device_class(usbd_serial::USB_CLASS_CDC)
            .max_packet_size_0(64)
            .expect("ep0 size")
            .build();

        Self {
            device,
            serial,
            line: String::new(),
            was_open: false,
        }
    }

    #[inline]
    fn bus_poll(&mut self) {
        let _ = self.device.poll(&mut [&mut self.serial]);
    }

    /// IRQ: keep bus + trickle AT priority / one log packet + light RX.
    #[inline]
    fn on_irq(&mut self) {
        self.bus_poll();
        self.drain_tx(1);
        self.ingest_rx(1);
    }

    fn service_main(&mut self) {
        self.bus_poll();
        self.note_state();
        self.maybe_banner();
        self.drain_tx(PKTS_MAIN);
        self.ingest_rx(8);
        self.bus_poll();
        let _ = self.serial.flush();
        self.bus_poll();
    }

    fn note_state(&mut self) {
        let tag = state_tag(self.device.state());
        CONFIGURED.store(tag == ST_CONFIGURED, Ordering::Relaxed);
        let prev = LAST_STATE.swap(tag, Ordering::Relaxed);
        if tag == prev {
            return;
        }
        match tag {
            ST_DEFAULT => log_always("USB state=Default"),
            ST_ADDRESSED => log_always("USB state=Addressed"),
            ST_CONFIGURED => log_always("USB state=Configured"),
            ST_SUSPEND => log_always("USB state=Suspend"),
            _ => {}
        }
    }

    fn maybe_banner(&mut self) {
        let open = self.serial.dtr();
        if open && !self.was_open {
            self.was_open = true;
            log_always("--- BPSTuner CDC ---");
            log_always("AT + log on this port; AT+LOG=0..3");
        } else if !open {
            self.was_open = false;
        }
    }

    /// Drain AT_TX first, then LOG_RING. Short packets only.
    fn drain_tx(&mut self, max_pkts: usize) {
        for _ in 0..max_pkts {
            let mut pkt = [0u8; PKT_MAX];
            let mut n = pop_ring(&AT_TX, &mut pkt);
            let from_at = n > 0;
            if n == 0 {
                n = pop_ring(&LOG_RING, &mut pkt);
            }
            if n == 0 {
                break;
            }
            match self.serial.write(&pkt[..n]) {
                Ok(w) if w > 0 => {
                    if w < n {
                        if from_at {
                            push_front_ring(&AT_TX, &pkt[w..n]);
                        } else {
                            push_front_ring(&LOG_RING, &pkt[w..n]);
                        }
                        break;
                    }
                }
                _ => {
                    if from_at {
                        push_front_ring(&AT_TX, &pkt[..n]);
                    } else {
                        push_front_ring(&LOG_RING, &pkt[..n]);
                    }
                    break;
                }
            }
        }
        let _ = self.serial.flush();
    }

    fn ingest_rx(&mut self, max_reads: usize) {
        let mut buf = [0u8; 64];
        for _ in 0..max_reads {
            match self.serial.read(&mut buf) {
                Ok(n) if n > 0 => {
                    for &b in &buf[..n] {
                        if b == b'\n' || b == b'\r' {
                            if self.line.is_empty() {
                                continue;
                            }
                            let mut out: String<CMD_LINE_CAP> = String::new();
                            let _ = out.push_str(self.line.as_str());
                            self.line.clear();
                            // Answer pure GETs / LOG here so they work even when
                            // main is mid-capture (no handle_at yet).
                            match crate::at_cmd::parse(out.as_str()) {
                                crate::at_cmd::AtAction::Ping => respond("OK"),
                                crate::at_cmd::AtAction::Identity => {
                                    respond_ok_with(crate::at_cmd::fmt_identity().as_str());
                                }
                                crate::at_cmd::AtAction::QueryLogLevel => {
                                    let mut body: String<24> = String::new();
                                    let _ =
                                        write!(&mut body, "+LOG: {}", crate::at_cmd::log_level());
                                    respond_ok_with(body.as_str());
                                }
                                crate::at_cmd::AtAction::SetLogLevel(l) => {
                                    crate::at_cmd::set_log_level(l);
                                    respond("OK");
                                    log_always("log level set");
                                }
                                crate::at_cmd::AtAction::Error => respond("ERROR"),
                                crate::at_cmd::AtAction::Ignore => {}
                                // Needs live track state / tuner — main.
                                _ => push_at_line(out),
                            }
                        } else if (0x20..=0x7e).contains(&b) {
                            if self.line.push(b as char).is_err() {
                                self.line.clear();
                            }
                        }
                    }
                }
                _ => break,
            }
        }
        // Push any fast-path replies immediately.
        self.drain_tx(4);
    }
}

// ---------------------------------------------------------------------------
// Init + IRQ
// ---------------------------------------------------------------------------

pub fn init(
    usb: hal::pac::USB,
    usb_dpram: hal::pac::USB_DPRAM,
    usb_clock: hal::clocks::UsbClock,
    resets: &mut hal::pac::RESETS,
    sys_hz: u32,
) {
    let stack = UsbStack::build(usb, usb_dpram, usb_clock, resets);
    critical_section::with(|cs| {
        *USB.borrow_ref_mut(cs) = Some(stack);
    });
    USB_IRQ_READY.store(true, Ordering::Release);

    unsafe {
        NVIC::unmask(hal::pac::Interrupt::USBCTRL_IRQ);
    }

    for _ in 0..800 {
        service();
        cortex_m::asm::delay(sys_hz / 1000);
    }
    log_always("=== BPSTuner USB-CDC up ===");
    log_always("Single ACM: AT + log. AT+LOG=0..3");
    service();
}

#[allow(non_snake_case)]
#[interrupt]
fn USBCTRL_IRQ() {
    if !USB_IRQ_READY.load(Ordering::Acquire) {
        return;
    }
    critical_section::with(|cs| {
        if let Some(u) = USB.borrow_ref_mut(cs).as_mut() {
            u.on_irq();
        }
    });
}
