//! In-place radix-4 DIT FFT for power-of-two lengths (32K preamble).
//!
//! Forward transform matching `rustfft` / host `PreambleOfdm` (no 1/N here —
//! caller applies `1/sqrt(N)` after, same as host).
//!
//! Two radix-2 stages are merged into one pass with three twiddle multiplies
//! per four outputs, and the loops run twiddle-outer / block-inner so each
//! twiddle set is computed once per stage position instead of once per
//! butterfly. Against the plain radix-2 loop this is about 2.3x fewer complex
//! multiplies and half the passes over the buffer.

use num_complex::Complex32;

use super::trig;

/// The running twiddle `v *= step` is re-seeded from `sincos` this often so
/// rounding does not accumulate across a long stage.
const RESEED: usize = 64;

/// In-place forward FFT. `buf.len()` must be a power of two.
///
/// RAM-resident on the target so its speed does not depend on where it lands
/// in flash (the shared XIP cache moved decode stages by up to 2x).
#[cfg_attr(target_os = "none", link_section = ".data.ramfunc")]
#[inline(never)]
pub fn fft_inplace(buf: &mut [Complex32]) {
    let n = buf.len();
    debug_assert!(n.is_power_of_two());
    if n < 2 {
        return;
    }

    // Bit-reversal permutation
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

    // Odd log2(n): one twiddle-free radix-2 stage first.
    let mut len = 1usize;
    if n.trailing_zeros() & 1 == 1 {
        let mut i = 0;
        while i < n {
            let a = buf[i];
            let b = buf[i + 1];
            buf[i] = a + b;
            buf[i + 1] = a - b;
            i += 2;
        }
        len = 2;
    }

    // Radix-4 stages: sub-blocks of `h` become blocks of `4h`.
    while len < n {
        let h = len;
        let span = 4 * h;
        // v = exp(-j*pi*k/(2h)) is the twiddle of the outer (length 4h) stage;
        // v^2 is the inner (length 2h) one.
        let ang = -core::f32::consts::PI / (2 * h) as f32;
        let (s, c) = trig::sincos_f32(ang);
        let step = Complex32::new(c, s);
        let mut v = Complex32::new(1.0, 0.0);
        for k in 0..h {
            if k % RESEED == 0 && k != 0 {
                let (s, c) = trig::sincos_f32(ang * k as f32);
                v = Complex32::new(c, s);
            }
            let u = v * v;
            let w3 = u * v;
            let mut i = k;
            if k == 0 {
                // Unit twiddles: no multiplies.
                while i < n {
                    let x0 = buf[i];
                    let t1 = buf[i + h];
                    let t2 = buf[i + 2 * h];
                    let t3 = buf[i + 3 * h];
                    let a = x0 + t1;
                    let b = x0 - t1;
                    let cc = t2 + t3;
                    let d = t2 - t3;
                    buf[i] = a + cc;
                    buf[i + 2 * h] = a - cc;
                    // -j*d = (d.im, -d.re)
                    buf[i + h] = Complex32::new(b.re + d.im, b.im - d.re);
                    buf[i + 3 * h] = Complex32::new(b.re - d.im, b.im + d.re);
                    i += span;
                }
            } else {
                while i < n {
                    let x0 = buf[i];
                    let t1 = buf[i + h] * u;
                    let t2 = buf[i + 2 * h] * v;
                    let t3 = buf[i + 3 * h] * w3;
                    let a = x0 + t1;
                    let b = x0 - t1;
                    let cc = t2 + t3;
                    let d = t2 - t3;
                    buf[i] = a + cc;
                    buf[i + 2 * h] = a - cc;
                    buf[i + h] = Complex32::new(b.re + d.im, b.im - d.re);
                    buf[i + 3 * h] = Complex32::new(b.re - d.im, b.im + d.re);
                    i += span;
                }
            }
            v = v * step;
        }
        len = span;
    }
}
