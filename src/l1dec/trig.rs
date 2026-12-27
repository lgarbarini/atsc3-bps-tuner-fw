//! f32 sine/cosine. `libm::sinf` / `cosf` reduce the argument in software `f64`,
//! and this chip's FPU is single precision only.
//!
//! Accurate to a few ulps on the FFT angles (`|x| ≤ π`) and to about `1e-4`
//! on mixer phases of a few hundred radians, which is the f32 ulp of the
//! phase itself.

use num_complex::Complex32;

/// `2/π`.
const INV_PIO2: f32 = f32::from_bits(0x3f22_f983);
/// `π/2` with the low 12 mantissa bits cleared, so `n * PIO2_HI` is exact
/// in f32 for `|n| < 4096`.
const PIO2_HI: f32 = f32::from_bits(0x3fc9_0000);
/// `π/2 - PIO2_HI`.
const PIO2_LO: f32 = f32::from_bits(0x39fd_aa22);

const S1: f32 = f32::from_bits(0xbe2a_aaab);
const S2: f32 = f32::from_bits(0x3c08_8889);
const S3: f32 = f32::from_bits(0xb950_0d01);
const S4: f32 = f32::from_bits(0x3638_ef1d);
const S5: f32 = f32::from_bits(0xb2d7_322b);

const C1: f32 = -0.5;
const C2: f32 = f32::from_bits(0x3d2a_aaab);
const C3: f32 = f32::from_bits(0xbab6_0b61);
const C4: f32 = f32::from_bits(0x37d0_0d01);
const C5: f32 = f32::from_bits(0xb493_f27e);

#[inline]
fn sin_quarter(z: f32) -> f32 {
    let z2 = z * z;
    let mut r = S4 + z2 * S5;
    r = S3 + z2 * r;
    r = S2 + z2 * r;
    r = S1 + z2 * r;
    z + (z * z2) * r
}

#[inline]
fn cos_quarter(z: f32) -> f32 {
    let z2 = z * z;
    let mut r = C4 + z2 * C5;
    r = C3 + z2 * r;
    r = C2 + z2 * r;
    r = C1 + z2 * r;
    1.0 + z2 * r
}

/// `(sin x, cos x)`, f32 only.
#[inline]
pub fn sincos_f32(x: f32) -> (f32, f32) {
    let n_f = libm::roundf(x * INV_PIO2);
    let y = (x - n_f * PIO2_HI) - n_f * PIO2_LO;
    let s = sin_quarter(y);
    let c = cos_quarter(y);
    match (n_f as i32) & 3 {
        0 => (s, c),
        1 => (c, -s),
        2 => (-s, -c),
        _ => (-c, s),
    }
}

/// `cos θ + j sin θ`.
#[inline]
pub fn cis_f32(theta: f32) -> Complex32 {
    let (s, c) = sincos_f32(theta);
    Complex32::new(c, s)
}

/// Square root. On the M33 this is the FPU's `vsqrt`; `libm::sqrtf` has no
/// 32-bit ARM path and is a software routine. Both are correctly rounded, so
/// the result is bit-identical.
#[inline(always)]
pub fn sqrtf(x: f32) -> f32 {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    {
        // Through a core register and a saved s0: rustc does not accept the
        // `sreg` operand class on this target.
        let mut v = x.to_bits();
        unsafe {
            core::arch::asm!(
                "vpush {{s0}}",
                "vmov s0, {v}",
                "vsqrt.f32 s0, s0",
                "vmov {v}, s0",
                "vpop {{s0}}",
                v = inout(reg) v,
            );
        }
        f32::from_bits(v)
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none")))]
    {
        libm::sqrtf(x)
    }
}
