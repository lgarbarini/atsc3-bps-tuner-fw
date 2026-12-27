//! Preamble mode selection from `preamble_structure` (A/321 §9.3).

use super::ofdm_meta::{OfdmGeom, OFDM_BLOB, OFDM_GEOMS, PS_MAP};

/// Decoded preamble geometry + L1-Basic FEC mode for one station.
#[derive(Clone, Copy, Debug)]
pub struct PreambleMode {
    pub ps: u8,
    pub fft: usize,
    pub gi: usize,
    pub fec_mode: u8,
    pub geom_idx: u8,
}

impl PreambleMode {
    /// Map bootstrap `preamble_structure` (0..160). `None` if out of range.
    pub fn from_ps(ps: u8) -> Option<Self> {
        if ps >= 160 {
            return None;
        }
        let (gi, fec, gidx) = PS_MAP[ps as usize];
        if gidx == 0xFF {
            return None;
        }
        let g = &OFDM_GEOMS[gidx as usize];
        Some(Self {
            ps,
            fft: g.fft as usize,
            gi: gi as usize,
            fec_mode: fec,
            geom_idx: gidx,
        })
    }

    /// True for L1-Basic FEC modes we implement (QPSK modes 1–3).
    pub fn fec_supported(self) -> bool {
        self.fec_mode >= 1 && self.fec_mode <= 3
    }

    pub fn geom(self) -> &'static OfdmGeom {
        &OFDM_GEOMS[self.geom_idx as usize]
    }

    pub fn pilot_amp(self) -> f32 {
        f32::from_bits(self.geom().pilot_amp_bits)
    }

    pub fn active(self) -> usize {
        self.geom().active as usize
    }

    pub fn data_cells(self) -> usize {
        self.geom().data_cells as usize
    }

    pub fn n_ref(self) -> usize {
        self.geom().n_ref as usize
    }

    pub fn preamble_dx(self) -> usize {
        self.geom().dx as usize
    }

    /// Flash-backed u16 table (little-endian packed).
    fn u16_slice(off: u32, n: usize) -> &'static [u8] {
        let o = off as usize;
        &OFDM_BLOB[o..o + n * 2]
    }

    pub fn data_idx_u16(self, i: usize) -> u16 {
        let g = self.geom();
        let o = g.data_off as usize + i * 2;
        u16::from_le_bytes([OFDM_BLOB[o], OFDM_BLOB[o + 1]])
    }

    pub fn ref_idx_u16(self, i: usize) -> u16 {
        let g = self.geom();
        let o = g.ref_off as usize + i * 2;
        u16::from_le_bytes([OFDM_BLOB[o], OFDM_BLOB[o + 1]])
    }

    pub fn h_u16(self, i: usize) -> u16 {
        let g = self.geom();
        let o = g.h_off as usize + i * 2;
        u16::from_le_bytes([OFDM_BLOB[o], OFDM_BLOB[o + 1]])
    }

    pub fn prbs_bit(self, i: usize) -> u8 {
        let g = self.geom();
        OFDM_BLOB[g.prbs_off as usize + i]
    }

    #[allow(dead_code)]
    pub fn data_bytes(self) -> &'static [u8] {
        let g = self.geom();
        Self::u16_slice(g.data_off, g.data_cells as usize)
    }
}

/// 32K GI-1024 FEC mode 1. Never applied implicitly; `AT+PS=110` forces it when
/// bootstrap signaling fails.
#[allow(dead_code)]
pub const DEFAULT_PS: u8 = 110;
