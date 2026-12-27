//! Host harness for the firmware LDPC decoder.
//!
//! Builds `src/l1dec/fec.rs` and its tables unchanged and decodes noisy
//! all-zero codewords (valid for any linear code; the CRC cannot pass, so
//! success is "syndrome 0 and every bit 0"). Reports frame success and mean
//! iterations per Es/N0.
//!
//!   cargo run --release --target x86_64-unknown-linux-gnu -- [trials]

#[path = "../../../src/l1dec/tables_ldpc.rs"]
#[allow(dead_code)]
mod tables_ldpc;
#[path = "../../../src/l1dec/tables_ldpc6.rs"]
#[allow(dead_code)]
mod tables_ldpc6;
#[path = "../../../src/l1dec/fec.rs"]
#[allow(dead_code)]
mod fec;

use fec::{decode_message, qpsk_llr_scale, LdpcScratch, LDPC_N, MAX_N_EDGES};
use num_complex::Complex32;
use std::time::Instant;

struct Rng(u64);
impl Rng {
    fn u(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 40) as f32 + 0.5) / (1u64 << 24) as f32
    }
    fn gauss(&mut self) -> f32 {
        (-2.0 * self.u().ln()).sqrt() * (core::f32::consts::TAU * self.u()).cos()
    }
}

struct Tally {
    ok: u32,
    iters: u64,
    secs: f64,
}

fn main() {
    let trials: u32 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(200);
    // (label, basic, fec_mode, msg_bits). L1-Basic is 200 bits; 600 is a
    // typical L1-Detail size for a single-PLP station.
    let cases = [
        ("L1B mode1", true, 1u8, 200usize),
        ("L1D mode1", false, 1, 600),
        ("L1D mode3", false, 3, 600),
        // FEC mode 3: L1-Basic, and a 232-bit L1-Detail that punctures ~91% of the
        // parity.
        ("L1B mode3", true, 3, 200),
        ("L1D mode3 small", false, 3, 232),
    ];
    let mut llr = vec![0i16; LDPC_N];
    let mut post = vec![0i16; LDPC_N];
    let mut edge = vec![0i16; MAX_N_EDGES];
    let mut hard = vec![0u8; LDPC_N];
    let mut msg = vec![0u8; 4096];
    let mut cells = vec![Complex32::new(0.0, 0.0); 8192];

    for (label, basic, mode, msg_bits) in cases {
        println!("\n{label} msg_bits={msg_bits}  ({trials} frames per point)");
        println!("  Es/N0 dB |    ok   iters    ms");
        for snr_x2 in (-18..=30).step_by(2) {
            let snr_db = snr_x2 as f32 * 0.5;
            let n0 = 10f32.powf(-snr_db / 10.0);
            let sigma = (n0 / 2.0).sqrt();
            let mut t = Tally { ok: 0, iters: 0, secs: 0.0 };
            let mut rng = Rng(0x9E37_79B9_7F4A_7C15 ^ (snr_x2 as u64).wrapping_mul(0x1234_5677));
            for _ in 0..trials {
                // All-zero bits: QPSK point (+1,+1)/sqrt(2), unit energy.
                for c in cells.iter_mut() {
                    *c = Complex32::new(
                        core::f32::consts::FRAC_1_SQRT_2 + sigma * rng.gauss(),
                        core::f32::consts::FRAC_1_SQRT_2 + sigma * rng.gauss(),
                    );
                }
                // Firmware LLR is scale * component; exact is 2*sqrt(2)/n0.
                let scale = qpsk_llr_scale(n0, 1.0) * core::f32::consts::FRAC_1_SQRT_2;
                let mut sc = LdpcScratch {
                    llr: &mut llr,
                    post: &mut post,
                    msg: &mut edge,
                    hard: &mut hard,
                };
                let t0 = Instant::now();
                let st = decode_message(&cells, msg_bits, basic, mode, scale, &mut sc, &mut msg);
                t.secs += t0.elapsed().as_secs_f64();
                t.iters += st.iters as u64;
                if st.iters > 0 && st.syndrome_w == 0 && sc.hard.iter().all(|&b| b == 0) {
                    t.ok += 1;
                }
            }
            println!(
                "  {snr_db:8.1} | {:5.1}%  {:5.1} {:5.2}",
                100.0 * t.ok as f32 / trials as f32,
                t.iters as f32 / trials as f32,
                1e3 * t.secs / trials as f64
            );
        }
    }
}
