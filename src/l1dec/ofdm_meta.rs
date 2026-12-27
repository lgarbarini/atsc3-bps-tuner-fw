#![allow(dead_code)]
// Derived from gr-atsc3, Copyright 2021-2023 Ron Economos.
// SPDX-License-Identifier: GPL-3.0-or-later
// Generated from gr-atsc3 tables; the generator is not included. Do not hand-edit.

// Auto-generated. Do not hand-edit.
// preamble_structure → (fft, gi, fec_mode, geom_idx)
// geom_idx indexes OFDM_GEOMS; 0xFF = unsupported ps

pub const N_GEOMS: usize = 19;
pub const CP_AMP: f32 = 2.6677;

#[derive(Clone, Copy)]
pub struct OfdmGeom {
    pub fft: u16,
    pub dx: u16,
    pub active: u16,
    pub max_carriers: u16,
    pub pilot_amp_bits: u32,
    pub data_cells: u16,
    pub n_ref: u16,
    pub data_off: u32,
    pub ref_off: u32,
    pub h_off: u32,
    pub prbs_off: u32,
}

pub static OFDM_GEOMS: [OfdmGeom; N_GEOMS] = [
    OfdmGeom {
        fft: 8192,
        dx: 16,
        active: 6529,
        max_carriers: 6913,
        pilot_amp_bits: 0x3febd3c3,
        data_cells: 6075,
        n_ref: 454,
        data_off: 0,
        ref_off: 12150,
        h_off: 13058,
        prbs_off: 25208,
    },
    OfdmGeom {
        fft: 8192,
        dx: 8,
        active: 6529,
        max_carriers: 6913,
        pilot_amp_bits: 0x3fc1bda5,
        data_cells: 5667,
        n_ref: 862,
        data_off: 31737,
        ref_off: 43071,
        h_off: 44795,
        prbs_off: 56129,
    },
    OfdmGeom {
        fft: 8192,
        dx: 6,
        active: 6529,
        max_carriers: 6913,
        pilot_amp_bits: 0x3fb28f5c,
        data_cells: 5395,
        n_ref: 1134,
        data_off: 62658,
        ref_off: 73448,
        h_off: 75716,
        prbs_off: 86506,
    },
    OfdmGeom {
        fft: 8192,
        dx: 4,
        active: 6529,
        max_carriers: 6913,
        pilot_amp_bits: 0x3f9d7a78,
        data_cells: 4851,
        n_ref: 1678,
        data_off: 93035,
        ref_off: 102737,
        h_off: 106093,
        prbs_off: 115795,
    },
    OfdmGeom {
        fft: 8192,
        dx: 3,
        active: 6529,
        max_carriers: 6913,
        pilot_amp_bits: 0x3f8dfa44,
        data_cells: 4307,
        n_ref: 2222,
        data_off: 122324,
        ref_off: 130938,
        h_off: 135382,
        prbs_off: 143996,
    },
    OfdmGeom {
        fft: 16384,
        dx: 32,
        active: 13057,
        max_carriers: 13825,
        pilot_amp_bits: 0x400c04ea,
        data_cells: 12558,
        n_ref: 499,
        data_off: 150525,
        ref_off: 175641,
        h_off: 176639,
        prbs_off: 201755,
    },
    OfdmGeom {
        fft: 16384,
        dx: 16,
        active: 13057,
        max_carriers: 13825,
        pilot_amp_bits: 0x3febd3c3,
        data_cells: 12150,
        n_ref: 907,
        data_off: 214812,
        ref_off: 239112,
        h_off: 240926,
        prbs_off: 265226,
    },
    OfdmGeom {
        fft: 16384,
        dx: 12,
        active: 13057,
        max_carriers: 13825,
        pilot_amp_bits: 0x3fd95e9e,
        data_cells: 11878,
        n_ref: 1179,
        data_off: 278283,
        ref_off: 302039,
        h_off: 304397,
        prbs_off: 328153,
    },
    OfdmGeom {
        fft: 16384,
        dx: 8,
        active: 13057,
        max_carriers: 13825,
        pilot_amp_bits: 0x3fc1bda5,
        data_cells: 11334,
        n_ref: 1723,
        data_off: 341210,
        ref_off: 363878,
        h_off: 367324,
        prbs_off: 389992,
    },
    OfdmGeom {
        fft: 16384,
        dx: 6,
        active: 13057,
        max_carriers: 13825,
        pilot_amp_bits: 0x3fb28f5c,
        data_cells: 10790,
        n_ref: 2267,
        data_off: 403049,
        ref_off: 424629,
        h_off: 429163,
        prbs_off: 450743,
    },
    OfdmGeom {
        fft: 16384,
        dx: 4,
        active: 13057,
        max_carriers: 13825,
        pilot_amp_bits: 0x3fa32618,
        data_cells: 9702,
        n_ref: 3355,
        data_off: 463800,
        ref_off: 483204,
        h_off: 489914,
        prbs_off: 509318,
    },
    OfdmGeom {
        fft: 16384,
        dx: 3,
        active: 13057,
        max_carriers: 13825,
        pilot_amp_bits: 0x3f94a8c1,
        data_cells: 8614,
        n_ref: 4443,
        data_off: 522375,
        ref_off: 539603,
        h_off: 548489,
        prbs_off: 565717,
    },
    OfdmGeom {
        fft: 32768,
        dx: 32,
        active: 26113,
        max_carriers: 27649,
        pilot_amp_bits: 0x400c04ea,
        data_cells: 25116,
        n_ref: 997,
        data_off: 578774,
        ref_off: 629006,
        h_off: 631000,
        prbs_off: 681232,
    },
    OfdmGeom {
        fft: 32768,
        dx: 24,
        active: 26113,
        max_carriers: 27649,
        pilot_amp_bits: 0x4002ab36,
        data_cells: 24844,
        n_ref: 1269,
        data_off: 707345,
        ref_off: 757033,
        h_off: 759571,
        prbs_off: 809259,
    },
    OfdmGeom {
        fft: 32768,
        dx: 16,
        active: 26113,
        max_carriers: 27649,
        pilot_amp_bits: 0x3febd3c3,
        data_cells: 24300,
        n_ref: 1813,
        data_off: 835372,
        ref_off: 883972,
        h_off: 887598,
        prbs_off: 936198,
    },
    OfdmGeom {
        fft: 32768,
        dx: 12,
        active: 26113,
        max_carriers: 27649,
        pilot_amp_bits: 0x3fd95e9e,
        data_cells: 23756,
        n_ref: 2357,
        data_off: 962311,
        ref_off: 1009823,
        h_off: 1014537,
        prbs_off: 1062049,
    },
    OfdmGeom {
        fft: 32768,
        dx: 8,
        active: 26113,
        max_carriers: 27649,
        pilot_amp_bits: 0x3fcade01,
        data_cells: 22668,
        n_ref: 3445,
        data_off: 1088162,
        ref_off: 1133498,
        h_off: 1140388,
        prbs_off: 1185724,
    },
    OfdmGeom {
        fft: 32768,
        dx: 6,
        active: 26113,
        max_carriers: 27649,
        pilot_amp_bits: 0x3fb902de,
        data_cells: 21580,
        n_ref: 4533,
        data_off: 1211837,
        ref_off: 1254997,
        h_off: 1264063,
        prbs_off: 1307223,
    },
    OfdmGeom {
        fft: 32768,
        dx: 3,
        active: 26113,
        max_carriers: 27649,
        pilot_amp_bits: 0x3f94a8c1,
        data_cells: 17228,
        n_ref: 8885,
        data_off: 1333336,
        ref_off: 1367792,
        h_off: 1385562,
        prbs_off: 1420018,
    },
];

/// Per preamble_structure: (gi, fec_mode, geom_idx). geom_idx=0xFF if OOR.
pub static PS_MAP: [(u16, u8, u8); 160] = [
    (192, 1, 0),   // ps=0
    (192, 2, 0),   // ps=1
    (192, 3, 0),   // ps=2
    (192, 4, 0),   // ps=3
    (192, 5, 0),   // ps=4
    (384, 1, 1),   // ps=5
    (384, 2, 1),   // ps=6
    (384, 3, 1),   // ps=7
    (384, 4, 1),   // ps=8
    (384, 5, 1),   // ps=9
    (512, 1, 2),   // ps=10
    (512, 2, 2),   // ps=11
    (512, 3, 2),   // ps=12
    (512, 4, 2),   // ps=13
    (512, 5, 2),   // ps=14
    (768, 1, 3),   // ps=15
    (768, 2, 3),   // ps=16
    (768, 3, 3),   // ps=17
    (768, 4, 3),   // ps=18
    (768, 5, 3),   // ps=19
    (1024, 1, 4),  // ps=20
    (1024, 2, 4),  // ps=21
    (1024, 3, 4),  // ps=22
    (1024, 4, 4),  // ps=23
    (1024, 5, 4),  // ps=24
    (1536, 1, 3),  // ps=25
    (1536, 2, 3),  // ps=26
    (1536, 3, 3),  // ps=27
    (1536, 4, 3),  // ps=28
    (1536, 5, 3),  // ps=29
    (2048, 1, 4),  // ps=30
    (2048, 2, 4),  // ps=31
    (2048, 3, 4),  // ps=32
    (2048, 4, 4),  // ps=33
    (2048, 5, 4),  // ps=34
    (192, 1, 5),   // ps=35
    (192, 2, 5),   // ps=36
    (192, 3, 5),   // ps=37
    (192, 4, 5),   // ps=38
    (192, 5, 5),   // ps=39
    (384, 1, 6),   // ps=40
    (384, 2, 6),   // ps=41
    (384, 3, 6),   // ps=42
    (384, 4, 6),   // ps=43
    (384, 5, 6),   // ps=44
    (512, 1, 7),   // ps=45
    (512, 2, 7),   // ps=46
    (512, 3, 7),   // ps=47
    (512, 4, 7),   // ps=48
    (512, 5, 7),   // ps=49
    (768, 1, 8),   // ps=50
    (768, 2, 8),   // ps=51
    (768, 3, 8),   // ps=52
    (768, 4, 8),   // ps=53
    (768, 5, 8),   // ps=54
    (1024, 1, 9),  // ps=55
    (1024, 2, 9),  // ps=56
    (1024, 3, 9),  // ps=57
    (1024, 4, 9),  // ps=58
    (1024, 5, 9),  // ps=59
    (1536, 1, 10), // ps=60
    (1536, 2, 10), // ps=61
    (1536, 3, 10), // ps=62
    (1536, 4, 10), // ps=63
    (1536, 5, 10), // ps=64
    (2048, 1, 11), // ps=65
    (2048, 2, 11), // ps=66
    (2048, 3, 11), // ps=67
    (2048, 4, 11), // ps=68
    (2048, 5, 11), // ps=69
    (2432, 1, 11), // ps=70
    (2432, 2, 11), // ps=71
    (2432, 3, 11), // ps=72
    (2432, 4, 11), // ps=73
    (2432, 5, 11), // ps=74
    (3072, 1, 10), // ps=75
    (3072, 2, 10), // ps=76
    (3072, 3, 10), // ps=77
    (3072, 4, 10), // ps=78
    (3072, 5, 10), // ps=79
    (3648, 1, 10), // ps=80
    (3648, 2, 10), // ps=81
    (3648, 3, 10), // ps=82
    (3648, 4, 10), // ps=83
    (3648, 5, 10), // ps=84
    (4096, 1, 11), // ps=85
    (4096, 2, 11), // ps=86
    (4096, 3, 11), // ps=87
    (4096, 4, 11), // ps=88
    (4096, 5, 11), // ps=89
    (192, 1, 12),  // ps=90
    (192, 2, 12),  // ps=91
    (192, 3, 12),  // ps=92
    (192, 4, 12),  // ps=93
    (192, 5, 12),  // ps=94
    (384, 1, 12),  // ps=95
    (384, 2, 12),  // ps=96
    (384, 3, 12),  // ps=97
    (384, 4, 12),  // ps=98
    (384, 5, 12),  // ps=99
    (512, 1, 13),  // ps=100
    (512, 2, 13),  // ps=101
    (512, 3, 13),  // ps=102
    (512, 4, 13),  // ps=103
    (512, 5, 13),  // ps=104
    (768, 1, 14),  // ps=105
    (768, 2, 14),  // ps=106
    (768, 3, 14),  // ps=107
    (768, 4, 14),  // ps=108
    (768, 5, 14),  // ps=109
    (1024, 1, 15), // ps=110
    (1024, 2, 15), // ps=111
    (1024, 3, 15), // ps=112
    (1024, 4, 15), // ps=113
    (1024, 5, 15), // ps=114
    (1536, 1, 16), // ps=115
    (1536, 2, 16), // ps=116
    (1536, 3, 16), // ps=117
    (1536, 4, 16), // ps=118
    (1536, 5, 16), // ps=119
    (2048, 1, 17), // ps=120
    (2048, 2, 17), // ps=121
    (2048, 3, 17), // ps=122
    (2048, 4, 17), // ps=123
    (2048, 5, 17), // ps=124
    (2432, 1, 17), // ps=125
    (2432, 2, 17), // ps=126
    (2432, 3, 17), // ps=127
    (2432, 4, 17), // ps=128
    (2432, 5, 17), // ps=129
    (3072, 1, 16), // ps=130
    (3072, 2, 16), // ps=131
    (3072, 3, 16), // ps=132
    (3072, 4, 16), // ps=133
    (3072, 5, 16), // ps=134
    (3648, 1, 16), // ps=135
    (3648, 2, 16), // ps=136
    (3648, 3, 16), // ps=137
    (3648, 4, 16), // ps=138
    (3648, 5, 16), // ps=139
    (4096, 1, 18), // ps=140
    (4096, 2, 18), // ps=141
    (4096, 3, 18), // ps=142
    (4096, 4, 18), // ps=143
    (4096, 5, 18), // ps=144
    (4864, 1, 18), // ps=145
    (4864, 2, 18), // ps=146
    (4864, 3, 18), // ps=147
    (4864, 4, 18), // ps=148
    (4864, 5, 18), // ps=149
    (0, 0, 0xFF),
    (0, 0, 0xFF),
    (0, 0, 0xFF),
    (0, 0, 0xFF),
    (0, 0, 0xFF),
    (0, 0, 0xFF),
    (0, 0, 0xFF),
    (0, 0, 0xFF),
    (0, 0, 0xFF),
    (0, 0, 0xFF),
];

/// OFDM binary blob — lives in persistent FLASH_TABLES (not re-flashed by default runner).
#[link_section = ".flash_tables"]
#[used]
static OFDM_BLOB_DATA: [u8; include_bytes!("ofdm_blob.bin").len()] =
    *include_bytes!("ofdm_blob.bin");
pub static OFDM_BLOB: &[u8] = &OFDM_BLOB_DATA;
