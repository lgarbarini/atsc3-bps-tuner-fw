//! Host check of the firmware FFT against an f64 reference.
//!
//! Builds `src/l1dec/fft.rs` and `trig.rs` unchanged. For each size the
//! firmware FFT of random data is compared with an f64 radix-2 FFT, and the
//! error is reported relative to the RMS output level.
//!
//!   cargo run --release --target x86_64-unknown-linux-gnu

mod l1dec {
    #[path = "../../../../src/l1dec/trig.rs"]
    #[allow(dead_code)]
    pub mod trig;
    #[path = "../../../../src/l1dec/fft.rs"]
    pub mod fft;
}
use l1dec::fft;

use num_complex::{Complex32, Complex64};
use std::time::Instant;

fn fft64(buf: &mut [Complex64]) {
    let n = buf.len();
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            buf.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let half = len / 2;
        for k in 0..half {
            let a = -std::f64::consts::PI * k as f64 / half as f64;
            let w = Complex64::new(a.cos(), a.sin());
            let mut i = k;
            while i < n {
                let u = buf[i];
                let v = buf[i + half] * w;
                buf[i] = u + v;
                buf[i + half] = u - v;
                i += len;
            }
        }
        len <<= 1;
    }
}

fn main() {
    let mut seed = 0x1234_5678_9abc_def1u64;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        ((seed >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
    };
    let mut worst = 0.0f64;
    for log2 in [1usize, 2, 3, 4, 5, 10, 13, 14, 15] {
        let n = 1 << log2;
        let x: Vec<Complex32> = (0..n).map(|_| Complex32::new(rnd(), rnd())).collect();
        let mut a = x.clone();
        let t0 = Instant::now();
        fft::fft_inplace(&mut a);
        let dt = t0.elapsed();
        let mut r: Vec<Complex64> = x.iter().map(|c| Complex64::new(c.re as f64, c.im as f64)).collect();
        fft64(&mut r);
        let rms = (r.iter().map(|c| c.norm_sqr()).sum::<f64>() / n as f64).sqrt();
        let max_err = a
            .iter()
            .zip(&r)
            .map(|(p, q)| (Complex64::new(p.re as f64, p.im as f64) - q).norm_sqr().sqrt())
            .fold(0.0, f64::max);
        let rel = max_err / rms;
        worst = worst.max(rel);
        println!("n={n:6}  max error / rms = {rel:.2e}  ({:.2} ms)", dt.as_secs_f64() * 1e3);
    }
    // Single tone: energy must land in exactly one bin.
    let n = 32768usize;
    let bin = 1234usize;
    let mut t: Vec<Complex32> = (0..n)
        .map(|i| {
            let a = 2.0 * std::f64::consts::PI * (bin * i % n) as f64 / n as f64;
            Complex32::new(a.cos() as f32, a.sin() as f32)
        })
        .collect();
    fft::fft_inplace(&mut t);
    let peak = t[bin].norm_sqr().sqrt() / n as f32;
    let leak = t.iter().enumerate().filter(|(i, _)| *i != bin).map(|(_, c)| c.norm_sqr().sqrt()).fold(0.0, f32::max) / n as f32;
    println!("tone at bin {bin}: peak {peak:.6}, worst other bin {leak:.2e}");
    println!("{}", if worst < 1e-4 && leak < 1e-4 { "PASS" } else { "FAIL" });
}
