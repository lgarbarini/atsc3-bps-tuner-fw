#!/usr/bin/env python3
"""Host decoder for one ATSC 3.0 data PLP from an `AT+PLPCAP` dump.

    plpdec.py cap.txt [--plp 16] [-v]

Chain (A/322, mirrored from the gr-atsc3 transmitter):
  board-rate IQ (6.25 Msps, Fs/4 mix of the AD9283 words)
  -> FFT resample to 6.912 Msps
  -> symbol timing from the bootstrap position in the dump + GI correlation
  -> per-symbol FFT, scattered-pilot channel estimate (time + frequency)
  -> data cells -> frequency de-interleave -> SBS null removal
  -> subframe cell stream -> PLP cells -> HTI de-interleave
  -> soft demap -> bit de-interleave -> LDPC (min-sum) -> descramble
  -> baseband packet header -> ALP packets

Station-independent: everything comes from the L1-Detail table in the dump.
Not done yet: QAM demapping (NUC tables), CTI, inter-subframe HTI, MIMO/MISO,
LDM, channel bonding, PAPR TR, BCH correction (the BCH remainder is checked).
"""
import argparse, base64, json, math, pathlib, re, sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
T = {k: np.array(v["data"]).reshape(v["shape"]) for k, v in json.load(open(HERE / "tables.json")).items()}

SYS_HZ = 6_912_000
BOOT_SAMPLES = 4 * 3072 * SYS_HZ // 6_144_000  # 2 ms of bootstrap at the system rate
FFT = {"8K": 8192, "16K": 16384, "32K": 32768}
CARRIERS = {8192: [6913, 6817, 6721, 6625, 6529], 16384: [13825, 13633, 13441, 13249, 13057],
            32768: [27649, 27265, 26881, 26497, 26113]}
SP_ORDER = ["3_2", "3_4", "4_2", "4_4", "6_2", "6_4", "8_2", "8_4", "12_2", "12_4", "16_2", "16_4",
            "24_2", "24_4", "32_2", "32_4"]
BITS = {"QPSK": 2, "16QAM": 4, "64QAM": 6, "256QAM": 8, "1024QAM": 10, "4096QAM": 12}

# FEC parameters (gr-atsc3 params.cc): rate -> (kbch, nbch, q1, q2, m1, m2) type A or (kbch, nbch, q) type B.
FEC_S = {2: (1992, 2160, 9, 30, 3240, 10800), 3: (3072, 3240, 3, 33, 1080, 11880),
         4: (4152, 4320, 3, 30, 1080, 10800), 5: (5232, 5400, 2, 28, 720, 10080),
         6: (6312, 6480, 27), 7: (7392, 7560, 24), 8: (8472, 8640, 21), 9: (9552, 9720, 18),
         10: (10632, 10800, 15), 11: (11712, 11880, 12), 12: (12792, 12960, 9), 13: (13872, 14040, 6)}
FEC_N = {2: (8448, 8640, 5, 151, 1800, 54360), 3: (12768, 12960, 5, 139, 1800, 50040),
         4: (17088, 17280, 5, 127, 1800, 45720), 5: (21408, 21600, 4, 116, 1440, 41760),
         6: (25728, 25920, 108), 7: (30048, 30240, 3, 93, 1080, 33480), 8: (34368, 34560, 84),
         9: (38688, 38880, 72), 10: (43008, 43200, 60), 11: (47328, 47520, 48), 12: (51648, 51840, 36),
         13: (55968, 56160, 24)}


def log(*a):
    print(*a, file=sys.stderr)


# --------------------------------------------------------------------------- dump

def parse_kv(s):
    return dict(re.findall(r"(\w+)=(\S+)", s))


def load_dump(path):
    d = {"sf": [], "plp": [], "words": []}
    pre = {"sf": [], "plp": []}
    for line in open(path):
        line = line.strip()
        if line.startswith("# "):
            line = line[2:]
            if line.startswith("PLPSF"):
                kv = parse_kv(line)
                kv["index"] = line.split()[1]
                pre["sf"].append(kv)
            elif line.startswith("PLP sf="):
                pre["plp"].append(parse_kv(line))
            continue
        if line.startswith("PLPCAP begin"):
            d["hdr"] = parse_kv(line)
        elif line.startswith("PLPCAP l1b"):
            d["l1b"] = parse_kv(line)
        elif line.startswith("PLPCAP pre "):
            d["pre"] = parse_kv(line)
        elif line.startswith("PLPCAP d "):
            d["words"].append(base64.b64decode(line[9:]))
        elif line.startswith("PLPSF"):
            kv = parse_kv(line)
            kv["index"] = line.split()[1]
            d["sf"].append(kv)
        elif line.startswith("PLP sf="):
            d["plp"].append(parse_kv(line))
        elif line.startswith("PLPCAP end"):
            d["end"] = parse_kv(line)
    if not d["plp"]:
        n_sf = len({s["index"] for s in pre["sf"]})
        d["sf"] = pre["sf"][-n_sf:] if n_sf else []
        d["plp"] = pre["plp"]
        ids = {}
        for q in d["plp"]:
            ids[q["id"]] = q
        d["plp"] = list(ids.values())
    raw = b"".join(d["words"])
    d["words"] = np.frombuffer(raw, dtype="<u4")
    if "end" in d:
        h = 0x811C9DC5
        for b in raw:
            h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
        if f"{h:08x}" != d["end"]["fnv"]:
            log(f"warning: fnv mismatch {h:08x} != {d['end']['fnv']}")
    return d


def mix_words(w):
    b = w.view(np.uint8).reshape(-1, 4).astype(np.int16) - 128
    return ((b[:, 0] - b[:, 2]) + 1j * (b[:, 3] - b[:, 1])).astype(np.complex64)


def resample_to_system(x, work_hz):
    """Exact band-limited resample by FFT: work_hz -> 6.912 MHz."""
    g = math.gcd(SYS_HZ, work_hz)
    up, dn = SYS_HZ // g, work_hz // g
    n = (len(x) // dn) * dn
    m = n * up // dn
    X = np.fft.fft(x[:n])
    Y = np.zeros(m, dtype=np.complex128)
    h = n // 2
    Y[:h] = X[:h]
    Y[m - (n - h):] = X[h:]
    return (np.fft.ifft(Y) * (m / n)).astype(np.complex64)


# --------------------------------------------------------------------------- OFDM geometry

def subframe_geom(sf):
    fft = FFT[sf["fft"]]
    gi = int(sf["gi"])
    nsym = int(sf["nsym"])
    sp = sf["sp"]
    m = re.match(r"SP(\d+)_(\d+)", sp)
    dx, dy = int(m.group(1)), int(m.group(2))
    cred = int(sf["cred"])
    sbs_first, sbs_last = (int(v) for v in sf["sbs"].split("/"))
    return dict(fft=fft, gi=gi, nsym=nsym, dx=dx, dy=dy, sp=f"{dx}_{dy}", cred=cred,
                carriers=CARRIERS[fft][cred], max_carriers=CARRIERS[fft][0], boost=int(sf["boost"]),
                sbs_first=sbs_first, sbs_last=sbs_last, null=int(sf["null"]), fi=int(sf["fi"]),
                index=int(sf["index"]))


def prbs_bits(n):
    out = np.zeros(n, dtype=np.int8)
    sr = 0x1B
    for i in range(n):
        out[i] = sr & 1
        b = (sr ^ (sr >> 1) ^ (sr >> 3) ^ (sr >> 4)) & 1
        sr >>= 1
        if b:
            sr |= 0x1000
    return out


def is_sbs(g, l):
    return (l == 0 and g["sbs_first"]) or (l == g["nsym"] - 1 and g["sbs_last"])


def carrier_map(g, l):
    """0 = data, 1 = scattered/edge pilot, 2 = continual pilot (gr-atsc3 pilotgenerator)."""
    c, mc, dx, dy = g["carriers"], g["max_carriers"], g["dx"], g["dy"]
    m = np.zeros(c, dtype=np.int8)
    shift = (mc - c) // 2
    cp = T[f"continual_pilot_table_{g['fft'] // 1024}K"].ravel()
    cp = cp[cp > shift] - shift
    cp = cp[cp < c]
    m[cp] = 2
    i = np.arange(c)
    if is_sbs(g, l):
        m[i % dx == 0] = 1
    else:
        m[i % (dx * dy) == dx * (l % dy)] = 1
    m[0] = m[c - 1] = 1
    for k in extra_pilots(g["fft"], g["sp"], g["cred"]):
        if k < c:
            m[k] = 1
    return m


def extra_pilots(fft, sp, cred):
    """Additional scattered pilots in data/SBS symbols (gr-atsc3 pilotgenerator init_pilots)."""
    even = (cred & 1) == 0
    if fft == 8192:
        t = {"3_2": [1731], "3_4": [1731, 2886, 5733], "4_2": [1732], "4_4": [1732, 2888, 5724],
             "6_2": [1734], "6_4": [1734, 2892, 5730], "8_2": [1736], "8_4": [1736, 2896, 5720],
             "12_2": [1740], "12_4": [1740, 2904, 5748], "16_2": [1744],
             "16_4": [1744] + ([2912, 5744] if even else []), "24_2": [], "24_4": [],
             "32_2": [1696] if even else [],
             "32_4": {0: [1696, 2880, 5728], 1: [], 2: [1696], 3: [1696, 2880], 4: [1696, 2880, 5728]}[cred]}
    elif fft == 16384:
        t = {"3_2": [3471], "3_4": [3471, 5778, 11469], "4_2": [3460], "4_4": [3460, 5768, 11452],
             "6_2": [3462], "6_4": [3462, 5772, 11466], "8_2": [3464], "8_4": [3464, 5776, 11448],
             "12_2": [3468], "12_4": [3468, 5784, 11460], "16_2": [3472], "16_4": [3472, 5792, 11440],
             "24_2": [3480], "24_4": [3480, 5808, 11496], "32_2": [3488],
             "32_4": [3488] + ([5824, 11488] if even else [])}
    else:
        t = {"3_2": [6939], "6_2": [6942], "8_2": [6920], "12_2": [6924], "16_2": [6928],
             "24_2": [6936], "32_2": [6944]}
    return t.get(sp, [])


def check_cell_counts(g):
    pi = SP_ORDER.index(g["sp"])
    name = f"{g['fft'] // 1024}K"
    want_d = T[f"data_cells_table_{name}"][pi][g["cred"]]
    want_s = T[f"sbs_cells_table_{name}"][pi][g["cred"]]
    want_sd = T[f"sbs_data_cells_table_{name}"][pi][g["cred"]][g["boost"]]
    l_data = 1 if g["sbs_first"] else 0
    got_d = int((carrier_map(g, l_data) == 0).sum())
    got_s = int((carrier_map(g, 0 if g["sbs_first"] else g["nsym"] - 1) == 0).sum())
    ok = got_d == want_d and got_s == want_s and want_s - want_sd == g["null"]
    log(f"cells: data {got_d}/{want_d} sbs {got_s}/{want_s} sbs_null {want_s - want_sd}/{g['null']} {'OK' if ok else 'MISMATCH'}")
    return want_d, want_s


# --------------------------------------------------------------------------- frequency interleaver

def fi_perm(fft, j, ncells):
    """H for frame symbol j (gr-atsc3 freqinterleaver): interleaved[n] = cells[H[n]]."""
    if fft == 8192:
        deg, logic, logic2, pe, po = 12, [0, 1, 4, 6], [0, 1, 4, 5, 9, 11], \
            [7, 1, 4, 2, 9, 6, 8, 10, 0, 3, 11, 5], [11, 4, 9, 3, 1, 2, 5, 0, 6, 7, 10, 8]
    elif fft == 16384:
        deg, logic, logic2, pe, po = 13, [0, 1, 4, 5, 9, 11], [0, 1, 2, 12], \
            [9, 7, 6, 10, 12, 5, 1, 11, 0, 2, 3, 4, 8], [6, 8, 10, 12, 2, 0, 4, 1, 11, 3, 5, 9, 7]
    else:
        deg, logic, logic2 = 14, [0, 1, 2, 12], [0, 1]
        pe = po = [7, 13, 3, 4, 9, 2, 12, 11, 1, 8, 10, 0, 5, 6]
    mask = (1 << deg) - 1
    states = 1 << (deg + 1)
    # symbol-offset generator, stepped on even symbols
    lfsr2 = 0
    for i in range(0, j + 1):
        if i % 2 == 0:
            if i == 0:
                lfsr2 = (mask << 1) | 1
            else:
                r = 0
                for k in logic2:
                    r ^= (lfsr2 >> k) & 1
                lfsr2 &= (mask << 1) | 1
                lfsr2 >>= 1
                lfsr2 |= r << deg
    ev, od = [], []
    lfsr = 0
    for s in range(states):
        if s < 2:
            lfsr = 0
        elif s == 2:
            lfsr = 1
        else:
            r = 0
            for k in logic:
                r ^= (lfsr >> k) & 1
            lfsr &= mask
            lfsr >>= 1
            lfsr |= r << (deg - 1)
        e = o = 0
        for n in range(deg):
            bit = (lfsr >> n) & 1
            e |= bit << pe[n]
            o |= bit << po[n]
        e = (e + (s % 2) * (states // 2)) ^ lfsr2
        o = (o + (s % 2) * (states // 2)) ^ lfsr2
        if e < ncells:
            ev.append(e)
        if o < ncells:
            od.append(o)
    ev, od = np.array(ev), np.array(od)
    if fft == 32768:
        inv = np.empty(ncells, dtype=np.int64)
        inv[od] = np.arange(ncells)
        ev = inv
    return ev if j % 2 == 0 else od


# --------------------------------------------------------------------------- demod

def gi_metric(x, start, fft, gi):
    a = x[start:start + gi]
    b = x[start + fft:start + fft + gi]
    if len(a) < gi or len(b) < gi:
        return 0.0, 0.0
    c = np.vdot(b, a)  # sum conj(b)*a ... phase = -2*pi*cfo*fft/fs
    e = np.sqrt(np.vdot(a, a).real * np.vdot(b, b).real) + 1e-9
    return abs(c) / e, np.angle(np.vdot(a, b))


def demod_symbols(y, g, sym_starts, frame_j0, conj, backoff):
    """FFT + channel estimate + equalize. Returns {l: (cells, h2, n0)} for symbols in window."""
    fft, gi, c = g["fft"], g["gi"], g["carriers"]
    prbs = prbs_bits(c)
    sign = 1.0 - 2.0 * prbs
    bins = (np.arange(c) - c // 2) % fft
    Y, maps = {}, {}
    for l, s in sym_starts.items():
        a = s + gi - backoff
        if a < 0 or a + fft > len(y):
            continue
        seg = y[a:a + fft]
        if conj:
            seg = np.conj(seg)
        F = np.fft.fft(seg) / np.sqrt(fft)
        # undo the FFT-window advance (phase ramp across carriers)
        k = np.arange(c) - c // 2
        Y[l] = F[bins] * np.exp(2j * np.pi * k * backoff / fft)
        maps[l] = carrier_map(g, l)
    out = {}
    ls = sorted(Y)
    for l in ls:
        m = maps[l]
        # time-interpolated pilot grid on every dx-th carrier when neighbours exist
        H = np.full(c, np.nan + 0j, dtype=np.complex128)
        sp = np.where(m == 1)[0]
        H[sp] = Y[l][sp] * sign[sp]
        if not is_sbs(g, l):
            grid = np.arange(0, c, g["dx"])
            for kk in grid:
                if m[kk] == 1:
                    continue
                prev = next((p for p in range(l - 1, l - g["dy"], -1) if p in maps and maps[p][kk] == 1), None)
                nxt = next((p for p in range(l + 1, l + g["dy"]) if p in maps and maps[p][kk] == 1), None)
                if prev is not None and nxt is not None:
                    t = (l - prev) / (nxt - prev)
                    H[kk] = (1 - t) * Y[prev][kk] * sign[kk] + t * Y[nxt][kk] * sign[kk]
        known = np.where(~np.isnan(H.real))[0]
        Hi = np.interp(np.arange(c), known, H[known].real) + 1j * np.interp(np.arange(c), known, H[known].imag)
        d = np.where(m == 0)[0]
        want = g["want_cells"][1 if is_sbs(g, l) else 0]
        if len(d) > want:
            # Even SP4_2 8K symbols have one more free carrier than A/322's N_data.
            # Which one A/322 drops is not settled here: drop the last (flagged).
            if not g.get("_warned"):
                log(f"note: symbol {l} has {len(d)} free carriers, A/322 N_data={want}; dropping the last")
                g["_warned"] = True
            d = d[:want]
        X = Y[l][d] / Hi[d]
        # scattered-pilot amplitude is boosted: renormalise data to unit power below
        out[l] = (X, np.abs(Hi[d]) ** 2)
    return out


# --------------------------------------------------------------------------- HTI

def hti_deinterleave(cells, fec_cells, nfec, n_ti_blocks, nfec_max, cell_interleaver):
    """Inverse of gr-atsc3's hybrid TI for one interleaving frame (no inter-subframe)."""
    nb = n_ti_blocks
    per = [nfec // nb + (1 if x >= nb - (nfec % nb) else 0) for x in range(nb)]
    nmax = nfec_max // nb + (1 if nfec_max % nb else 0)
    out_blocks = []
    pos = 0
    for x in range(nb):
        n = per[x]
        vo = (nmax - n) * fec_cells
        H = []
        for i in range(fec_cells * nmax):
            Ri = i % fec_cells
            Ti = Ri % nmax
            Ci = (Ti + i // fec_cells) % nmax
            if fec_cells * Ci + Ri >= vo:
                H.append(fec_cells * Ci + Ri)
        H = np.array(H) - vo
        blk = cells[pos:pos + n * fec_cells]
        pos += n * fec_cells
        de = np.empty_like(blk)
        de[H] = blk
        out_blocks.append(de)
    cells = np.concatenate(out_blocks)
    if cell_interleaver:
        raise NotImplementedError("HTI cell interleaver")
    return cells


# --------------------------------------------------------------------------- FEC

def bit_deinterleave(llr, nldpc, rate, mod, nbits):
    """Inverse of gr-atsc3 interleaver_bb (QPSK, block type A)."""
    if mod != "QPSK":
        raise NotImplementedError(mod)
    tag = "S" if nldpc == 16200 else "N"
    gt = T[f"group_tab_{rate}_15{tag}_{mod}"].ravel()
    p = (FEC_S if tag == "S" else FEC_N)[rate]
    nr2 = 180 if (tag == "S" and nldpc == 16200) else 0
    # gr-atsc3: QPSK has nr2=180 for short frames only on some rates; derive from cell count
    cells = nldpc // 2
    # c1/c2 columns: pairs (c1[j], c2[j]); first `rows` from the main area, then nr2 tail pairs
    nr2 = QPSK_NR2.get((tag, rate), 0)
    rows = cells - nr2
    tempv = np.empty(nldpc)
    pairs = llr.reshape(-1, 2)
    tempv[0:rows] = pairs[:rows, 0]
    tempv[rows:2 * rows] = pairs[:rows, 1]
    if nr2:
        r2 = nldpc - nr2 * 2
        tempv[r2:r2 + nr2] = pairs[rows:, 0]
        tempv[r2 + nr2:r2 + 2 * nr2] = pairs[rows:, 1]
    # group de-interleave
    tempu = np.empty(nldpc)
    for j, blk in enumerate(gt):
        tempu[blk * 360:(blk + 1) * 360] = tempv[j * 360:(j + 1) * 360]
    if len(p) == 3:  # type B: undo parity interleave
        nbch, q = p[1], p[2]
        out = tempu.copy()
        par = tempu[nbch:]
        orig = np.empty_like(par)
        # tempu[nbch + 360*t + s] = in[q*s + t]
        t = np.arange(q)[:, None]
        s = np.arange(360)[None, :]
        orig[(q * s + t).ravel()] = par[(360 * t + s).ravel()]
        out[nbch:] = orig
        return out
    return tempu


QPSK_NR2 = {}


def _init_qpsk_nr2(src_dir=None):
    # gr-atsc3 interleaver_bb: for QPSK the short-frame codes use nr2=180 except a few
    # (values copied from its constructor; all short QPSK are 180, normal 0 or 180).
    for r in range(2, 14):
        QPSK_NR2[("S", r)] = 180


_init_qpsk_nr2()


def ldpc_H(nldpc, rate):
    tag = "S" if nldpc == 16200 else "N"
    p = (FEC_S if tag == "S" else FEC_N)[rate]
    tab = T[f"ldpc_tab_{rate}_15{tag}"]
    rows_c, rows_v = [], []
    nbch = p[1]
    if len(p) == 6:
        _, K, q1, q2, m1, m2 = p
        # position of pre-interleave parity b[j] in the codeword
        def ppos(j):
            j = np.asarray(j)
            in1 = j < m1
            s1, t1 = j // q1, j % q1
            jj = j - m1
            s2, t2 = jj // q2, jj % q2
            return np.where(in1, K + 360 * t1 + s1, K + m1 + 360 * t2 + s2)
        im = 0
        for row in tab:
            cnt = row[0]
            xs = row[1:1 + cnt]
            for n in range(360):
                for x in xs:
                    if x < m1:
                        r = (x + n * q1) % m1
                    else:
                        r = m1 + (x - m1 + n * q2) % m2
                    rows_c.append(r)
                    rows_v.append(im)
                im += 1
        # parity variables: check r has b[r]; part 1 also b[r-1]
        j = np.arange(m1 + m2)
        rows_c += list(j)
        rows_v += list(ppos(j))
        j1 = np.arange(1, m1)
        rows_c += list(j1)
        rows_v += list(ppos(j1 - 1))
        M = m1 + m2
    else:
        _, K, q = p
        M = nldpc - K
        im = 0
        for row in tab:
            cnt = row[0]
            xs = row[1:1 + cnt]
            for n in range(360):
                for x in xs:
                    rows_c.append((x + n * q) % M)
                    rows_v.append(im)
                im += 1
        j = np.arange(M)
        rows_c += list(j)
        rows_v += list(K + j)
        rows_c += list(j[1:])
        rows_v += list(K + j[:-1])
    return np.array(rows_c), np.array(rows_v), M


def ldpc_decode(llr, chk, var, M, iters=50, alpha=0.75):
    order = np.argsort(chk, kind="stable")
    chk, var = chk[order], var[order]
    starts = np.r_[0, np.flatnonzero(np.diff(chk)) + 1]
    deg = np.diff(np.r_[starts, len(chk)])
    c2v = np.zeros(len(chk))
    L = llr.astype(np.float64).copy()
    for it in range(iters):
        v2c = L[var] - c2v
        a = np.abs(v2c)
        sg = np.where(v2c < 0, -1.0, 1.0)
        sprod = np.multiply.reduceat(sg, starts)
        m1 = np.minimum.reduceat(a, starts)
        m1e = np.repeat(m1, deg)
        is_min = a == m1e
        # first occurrence of the min per check
        first = np.zeros(len(a), dtype=bool)
        idx = np.flatnonzero(is_min)
        ck = np.repeat(np.arange(len(starts)), deg)[idx]
        _, u = np.unique(ck, return_index=True)
        first[idx[u]] = True
        a2 = np.where(first, np.inf, a)
        m2 = np.minimum.reduceat(a2, starts)
        mag = np.where(first, np.repeat(m2, deg), m1e)
        c2v = alpha * np.repeat(sprod, deg) * sg * mag
        L = llr + np.bincount(var, weights=c2v, minlength=len(llr))
        hard = (L < 0).astype(np.int8)
        synd = np.bitwise_xor.reduceat(hard[var], starts)
        w = int(synd.sum())
        if w == 0:
            return hard, it + 1, 0
    return hard, iters, w


_POLYS_S = [
    [1, 1, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1], [1, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 0, 0, 1],
    [1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 0, 1], [1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 1, 0, 1, 0, 1],
    [1, 0, 1, 0, 1, 0, 1, 0, 1, 1, 0, 1, 0, 1, 1], [1, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1],
    [1, 0, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 0, 1, 1], [1, 0, 0, 0, 0, 1, 0, 0, 1, 1, 1, 1, 0, 0, 1],
    [1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1], [1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 1],
    [1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 1], [1, 1, 1, 1, 0, 1, 1, 1, 1, 0, 1, 0, 0, 1, 1]]
_POLYS_N = [
    [1, 0, 1, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1], [1, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0, 0, 0, 0, 1], [1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 1, 0, 1],
    [1, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 1], [1, 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1],
    [1, 0, 1, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0, 1, 0, 1, 1], [1, 1, 1, 0, 0, 1, 1, 0, 1, 1, 0, 0, 1, 1, 1, 0, 1],
    [1, 0, 0, 0, 0, 1, 0, 1, 0, 1, 1, 1, 0, 0, 0, 0, 1], [1, 1, 1, 0, 0, 1, 0, 1, 1, 0, 1, 0, 1, 1, 1, 0, 1],
    [1, 0, 1, 1, 0, 1, 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 1], [1, 1, 0, 0, 0, 1, 1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 1]]


def _gf2_mul(a, b):
    r = 0
    while b:
        if b & 1:
            r ^= a
        a <<= 1
        b >>= 1
    return r


def bch_generator(short):
    g = 1
    for p in (_POLYS_S if short else _POLYS_N):
        g = _gf2_mul(g, sum(c << i for i, c in enumerate(p)))
    return g


def bch_remainder(bits, g):
    """Codeword bits (first = highest power) mod g; 0 for a valid BCH codeword."""
    v = int("".join("1" if b else "0" for b in bits), 2)
    dg = g.bit_length() - 1
    while v.bit_length() - 1 >= dg:
        v ^= g << (v.bit_length() - 1 - dg)
    return v


def bb_descramble(bits):
    out = bits.copy()
    sr = 0x18F
    i = 0
    while i < len(bits):
        packed = ((sr & 0x4) << 5) | ((sr & 0x8) << 3) | ((sr & 0x10) << 1) | ((sr & 0x20) >> 1) | \
                 ((sr & 0x200) >> 6) | ((sr & 0x1000) >> 10) | ((sr & 0x2000) >> 12) | ((sr & 0x8000) >> 15)
        for n in range(7, -1, -1):
            if i >= len(bits):
                break
            out[i] ^= (packed >> n) & 1
            i += 1
        b = sr & 1
        sr >>= 1
        if b:
            sr ^= 0xD31C
    return out


def parse_bbp(data):
    b0 = data[0]
    mode = b0 >> 7
    ptr = b0 & 0x7F
    hdr = 1
    ofi = 0
    if mode:
        b1 = data[1]
        ptr |= (b1 >> 2) << 7
        ofi = b1 & 3
        hdr = 2
    info = dict(mode=mode, pointer=ptr, ofi=ofi)
    if ofi == 1:  # short extension
        et = data[hdr] >> 5
        el = data[hdr] & 0x1F
        info.update(ext_type=et, ext_len=el)
        hdr += 1 + el
    elif ofi == 2:  # long extension
        et = data[hdr] >> 5
        el = (data[hdr] & 0x1F) | (data[hdr + 1] << 5)
        info.update(ext_type=et, ext_len=el)
        hdr += 2 + el
    elif ofi == 3:
        info["mixed_ext"] = True
    info["hdr_len"] = hdr
    return info


def parse_ipv4_udp(b):
    if b[0] >> 4 != 4 or b[9] != 17:
        return None
    ihl = (b[0] & 15) * 4
    tot = int.from_bytes(b[2:4], "big")
    ip = lambda x: ".".join(str(v) for v in x)
    sp, dp, ulen = (int.from_bytes(b[ihl + i:ihl + i + 2], "big") for i in (0, 2, 4))
    return dict(src=f"{ip(b[12:16])}:{sp}", dst=f"{ip(b[16:20])}:{dp}", data=bytes(b[ihl + 8:min(ihl + ulen, tot, len(b))]))


def parse_lmt(b):
    """Link Mapping Table (A/330): [(plp, source, destination)]."""
    ip = lambda x: ".".join(str(v) for v in x)
    out = []
    i = 1
    for _ in range((b[0] >> 2) + 1):
        pid, k = b[i] >> 2, b[i + 1]
        i += 2
        for _ in range(k):
            sp, dp = (int.from_bytes(b[i + j:i + j + 2], "big") for j in (8, 10))
            out.append((pid, f"{ip(b[i:i + 4])}:{sp}", f"{ip(b[i + 4:i + 8])}:{dp}"))
            i += 13 + (b[i + 12] >> 7) + ((b[i + 12] >> 6) & 1)
    return out


def parse_alp(buf):
    pkts = []
    i = 0
    while i + 2 <= len(buf):
        b0, b1 = buf[i], buf[i + 1]
        ptype = b0 >> 5
        pc = (b0 >> 4) & 1
        hm = (b0 >> 3) & 1
        length = ((b0 & 7) << 8) | b1
        h = 2
        p = dict(off=i, type=ptype, pc=pc, hm=hm, length=length)
        if pc == 0 and hm == 1:  # single packet, header-mode: length MSB + flags
            if i + 3 > len(buf):
                break
            ab = buf[i + 2]
            p["length"] = length | ((ab >> 3) << 11)
            p["sif"] = (ab >> 1) & 1
            p["hef"] = ab & 1
            h = 3
        elif pc == 1:
            if i + 3 > len(buf):
                break
            ab = buf[i + 2]
            p["seg_or_concat"] = ab
            h = 3
        if ptype == 4:  # link-layer signaling: 5 more header bytes, not counted in length (A/330)
            p["sig"] = bytes(buf[i + h:i + h + 5])
            h += 5
        p["hdr"] = h
        end = i + h + p["length"]
        p["payload"] = bytes(buf[i + h:min(end, len(buf))])
        p["truncated"] = end > len(buf)
        pkts.append(p)
        if p["length"] == 0 and ptype == 0:
            break
        i = end
    return pkts


# --------------------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--plp", type=int, help="PLP id (default: the smallest non-LLS PLP)")
    ap.add_argument("--cell-origin", choices=["payload", "preamble"], default="preamble",
                    help="subframe-0 cell 0: after L1-Detail in the preamble (A/322, default) or the first payload symbol")
    ap.add_argument("--l1-cells", type=int, help="L1-Basic + L1-Detail cells (default: from the dump header)")
    ap.add_argument("--pre-fft", type=int, help="preamble FFT (default: subframe 0's)")
    ap.add_argument("--pre-gi", type=int, help="preamble GI samples (default: subframe 0's)")
    ap.add_argument("--iters", type=int, default=60)
    ap.add_argument("--try-conj", action="store_true", help="also try the spectrally inverted IQ")
    ap.add_argument("--alpha", type=float, default=0.75)
    ap.add_argument("--force", action="store_true", help="parse the payload even if LDPC did not converge")
    ap.add_argument("--llr-gain", type=float, default=1.0)
    ap.add_argument("--llr-clip", type=float, default=30.0)
    ap.add_argument("-v", "--verbose", action="store_true")
    ap.add_argument("--save-cells", help="write the PLP's equalized cells (npy)")
    a = ap.parse_args()

    d = load_dump(a.dump)
    hdr, l1b = d["hdr"], d.get("l1b", {})
    sfs = [subframe_geom(s) for s in d["sf"]]
    plps = d["plp"]
    if a.plp is None:
        cand = [p for p in plps if p["lls"] == "0"]
        p = min(cand, key=lambda p: int(p["size"]))
    else:
        p = next(p for p in plps if int(p["id"]) == a.plp)
    log(f"PLP {p['id']}: sf={p['sf']} start={p['start']} size={p['size']} {p['fec']} {p['mod']} {p['cod']} ti={p['ti']}")
    g = sfs[int(p["sf"])]
    check_cell_counts(g)

    work_hz = int(hdr["work_hz"])
    x = mix_words(d["words"])
    y = resample_to_system(x, work_hz)
    boot = int(hdr["peak_rel"]) * SYS_HZ / work_hz  # bootstrap CP start, system samples
    log(f"window {len(y)} sys samples, bootstrap at {boot:.1f} ({boot / SYS_HZ * 1e3:.3f} ms)")

    cfo = float(hdr["cfo"]) if hdr.get("cfo", "NaN") != "NaN" else 0.0
    n = np.arange(len(y))
    y = y * np.exp(-2j * np.pi * cfo * n / SYS_HZ).astype(np.complex64)

    n_pre = int(l1b.get("pre_nsym", 1))
    pre = d.get("pre", {})
    pre_fft = a.pre_fft or int(pre.get("fft", sfs[0]["fft"]))
    pre_gi = a.pre_gi or int(pre.get("gi", sfs[0]["gi"]))
    exs = int(l1b.get("exs", 0)) if l1b.get("flm") == "0" else 0
    # symbol starts (frame-relative system samples)
    t = BOOT_SAMPLES + n_pre * (pre_fft + pre_gi)
    starts = {}
    for sf in sfs:
        sl = sf["fft"] + sf["gi"] + exs
        for l in range(sf["nsym"]):
            starts[(sf["index"], l)] = t + l * sl
        t += sf["nsym"] * sl
    log(f"frame length from L1: {t / SYS_HZ * 1e3:.4f} ms")

    sfi = g["index"]
    win = {l: int(round(boot + starts[(sfi, l)])) for l in range(g["nsym"])}
    inwin = [l for l, s in win.items() if s >= 0 and s + g["fft"] + g["gi"] <= len(y)]
    log(f"subframe {sfi} symbols in window: {inwin[0] if inwin else None}..{inwin[-1] if inwin else None}")

    # fine timing + residual CFO from the guard interval
    best = (0, 0)
    for dt in range(-400, 401, 2):
        acc = 0
        for l in inwin:
            acc += gi_metric(y, win[l] + dt, g["fft"], g["gi"])[0]
        if acc > best[0]:
            best = (acc, dt)
    dt = best[1]
    # A symbol cut by a gap in the recording (or timed across one) loses its GI match: erase it.
    gm = {l: gi_metric(y, win[l] + dt, g["fft"], g["gi"])[0] for l in inwin}
    lost = [l for l in inwin if gm[l] < 0.5 * max(gm.values())]
    if lost:
        log(f"symbols {lost} fail the GI check (erased)")
        inwin = [l for l in inwin if l not in lost]
    ph = np.angle(sum(np.vdot(y[win[l] + dt + g["fft"]:win[l] + dt + g["fft"] + g["gi"]],
                              y[win[l] + dt:win[l] + dt + g["gi"]]) for l in inwin))
    rcfo = -ph * SYS_HZ / (2 * np.pi * g["fft"])
    log(f"GI timing offset {dt} samples, metric {best[0] / max(len(inwin), 1):.3f}, residual CFO {rcfo:.1f} Hz")
    y = y * np.exp(-2j * np.pi * rcfo * n / SYS_HZ).astype(np.complex64)
    win = {l: s + dt for l, s in win.items()}

    # which symbols hold the PLP?
    data_c, sbs_c = check_cell_counts(g)
    g["want_cells"] = (data_c, sbs_c)
    per_sym = [sbs_c if is_sbs(g, l) else data_c for l in range(g["nsym"])]
    useful = [c - (g["null"] if is_sbs(g, l) else 0) for l, c in enumerate(per_sym)]
    cum = np.r_[0, np.cumsum(useful)]
    log(f"subframe cells (payload symbols, nulls removed): {cum[-1]}; PLPs signal "
        f"{sum(int(q['size']) for q in plps if q['sf'] == p['sf'])}")

    origins = [a.cell_origin]
    if a.l1_cells is None and int(l1b.get("l1b_cells", 0)) > 0:
        a.l1_cells = int(l1b["l1b_cells"]) + int(l1b["l1d_cells"])
        log(f"L1 cells: L1-Basic {l1b['l1b_cells']} + L1-Detail {l1b['l1d_cells']} = {a.l1_cells}")
    frame_j0 = n_pre if sfi == 0 else None
    if frame_j0 is None:
        frame_j0 = 0  # TODO: symbol index base for later subframes
    for conj in ((False, True) if a.try_conj else (False,)):
        backoff = g["gi"] // 4
        eq = demod_symbols(y, g, {l: win[l] for l in inwin}, frame_j0, conj, backoff)
        # pilot sanity: power of data cells vs pilot-predicted
        got = {}
        for l in inwin:
            X, h2 = eq[l]
            j = frame_j0 + l
            if g["fi"]:
                H = fi_perm(g["fft"], j, per_sym[l])
                cells = np.empty_like(X)
                cells[H] = X
                hh = np.empty_like(h2)
                hh[H] = h2
            else:
                cells, hh = X, h2
            if is_sbs(g, l):
                ln = g["null"] // 2
                rn = g["null"] - ln
                cells = cells[ln:len(cells) - rn]
                hh = hh[ln:len(hh) - rn]
            got[l] = (cells, hh)
        allc = np.concatenate([got[l][0] for l in inwin])
        pw = np.mean(np.abs(allc) ** 2)
        for l in inwin:
            got[l] = (got[l][0] / np.sqrt(pw), got[l][1] * pw)
        q = np.concatenate([got[l][0] for l in inwin])
        evm_qpsk = np.mean((np.abs(q.real) - 1 / np.sqrt(2)) ** 2 + (np.abs(q.imag) - 1 / np.sqrt(2)) ** 2)
        log(f"conj={conj}: QPSK EVM-ish {10 * np.log10(evm_qpsk + 1e-12):.1f} dB over all window cells")
        for origin in origins:
            off = 0
            if origin == "preamble" and sfi == 0:
                if a.l1_cells is None:
                    log("  origin=preamble needs --l1-cells; skipping")
                    continue
                pre_cells = preamble_data_cells(pre, l1b, n_pre)
                if pre_cells is None:
                    log("  preamble geometry unknown (old dump?): assuming 8K table row for the GI")
                    pre_cells = T["preamble_cells_table"][[192, 384, 512, 768, 1024, 1536, 2048].index(pre_gi)][4]
                off = pre_cells - a.l1_cells
            start, size = int(p["start"]) - off, int(p["size"])
            lead = max(-start, 0)  # cells carried in the preamble symbols: not demodulated here
            if lead:
                log(f"  origin={origin}: first {lead} PLP cells are in the preamble (erased)")
                start, size = 0, size - lead
            l0 = int(np.searchsorted(cum, start, side="right") - 1)
            l1 = int(np.searchsorted(cum, start + size, side="left") - 1)
            miss = [l for l in range(l0, l1 + 1) if l not in got]
            if len(miss) == l1 + 1 - l0:
                log(f"  origin={origin}: PLP spans symbols {l0}..{l1}, none in window")
                continue
            for l in miss:  # erasures: |H|^2 = 0 gives LLR 0
                got[l] = (np.zeros(useful[l], dtype=np.complex128), np.zeros(useful[l]))
            if miss:
                log(f"  origin={origin}: PLP spans symbols {l0}..{l1}, {miss} not in window (erased)")
            stream = np.concatenate([got[l][0] for l in range(l0, l1 + 1)])
            hstream = np.concatenate([got[l][1] for l in range(l0, l1 + 1)])
            o = start - cum[l0]
            cells = np.r_[np.zeros(lead, dtype=stream.dtype), stream[o:o + size]]
            h2 = np.r_[np.zeros(lead), hstream[o:o + size]]
            if a.save_cells:
                np.save(a.save_cells, cells)
            decode_plp(p, cells, h2, a, f"conj={int(conj)} origin={origin} sym {l0}..{l1}")


def preamble_data_cells(pre, l1b, n_pre):
    """Cells in all preamble symbols (first + subsequent), from the firmware's geometry."""
    if "cells0" not in pre:
        return None
    c0 = int(pre["cells0"])
    rows = [r for r in T["preamble_cells_table"] if r[4] == c0]
    total = c0
    if n_pre > 1:
        if not rows:
            raise ValueError(f"no preamble_cells_table row with first-symbol cells {c0}")
        cred = int(l1b.get("pre_cred", 0))
        papr = 0
        if l1b.get("papr") in ("2", "3"):  # TR: reserved carriers in subsequent preambles
            papr = {8192: 72, 16384: 144, 32768: 288}[int(pre["fft"])]
        total += (n_pre - 1) * (int(rows[0][cred]) - papr)
    return total


def decode_plp(p, cells, h2, a, tag):
    mod = p["mod"]
    rate = int(p["cod"].split("/")[0])
    nldpc = 16200 if "16K" in p["fec"] else 64800
    fec_cells = nldpc // BITS[mod]
    size = len(cells)
    if p["ti"] == "HTI":
        nfec = int(p["fecb"]) + 1
        nmax = int(p["fecmax"]) + 1
        cells = hti_deinterleave(cells[:nfec * fec_cells], fec_cells, nfec, int(p["tib"]), nmax, int(p["ci"]))
        h2 = hti_deinterleave(h2[:nfec * fec_cells], fec_cells, nfec, int(p["tib"]), nmax, int(p["ci"]))
    elif p["ti"] != "none":
        log(f"  {tag}: TI {p['ti']} not supported")
        return
    nblocks = len(cells) // fec_cells
    if mod != "QPSK":
        log(f"  {tag}: {mod} demap not implemented")
        return
    # Scale to unit QPSK on reliable cells, then LLR = 2*sqrt2*x*|H|^2/N0 (ZF noise is N0/|H|^2).
    # Cells of symbols outside the window have h2 = 0 (erasures).
    h2 = h2 / np.median(h2[h2 > 0])
    good = h2 > 0.5
    cells = cells / np.sqrt(np.mean(np.abs(cells[good]) ** 2))
    hard = (np.sign(cells.real) + 1j * np.sign(cells.imag)) / np.sqrt(2)
    n0 = np.mean((np.abs(cells - hard) ** 2 * h2)[good]) / np.mean(h2[good])
    snr = 10 * np.log10(1 / max(n0, 1e-9))
    chk, var, M = ldpc_H(nldpc, rate)
    p_fec = (FEC_S if nldpc == 16200 else FEC_N)[rate]
    kbch = p_fec[0]
    alp = None  # ALP bytes of consecutive good blocks, from the first packet start
    for b in range(nblocks):
        cb = cells[b * fec_cells:(b + 1) * fec_cells]
        hb = h2[b * fec_cells:(b + 1) * fec_cells]
        # y0 on Q, y1 on I; LLR>0 => bit 0
        sc = 2 * np.sqrt(2) / n0 * hb
        llr = np.empty(nldpc)
        llr[0::2] = cb.imag * sc
        llr[1::2] = cb.real * sc
        llr = np.clip(llr * a.llr_gain, -a.llr_clip, a.llr_clip)
        if np.count_nonzero(llr) < kbch:
            log(f"  {tag} block {b}: mostly erased, skipped")
            print_alp(p, alp)
            alp = None
            continue
        llr = bit_deinterleave(llr, nldpc, rate, mod, BITS[mod])
        hard_bits, its, w = ldpc_decode(llr, chk, var, M, iters=a.iters, alpha=a.alpha)
        if a.verbose:
            raw = (llr < 0).astype(np.int8)
            sy = np.bincount(chk, weights=raw[var], minlength=M).astype(int) % 2
            fails = np.flatnonzero(sy)
            sy2 = np.bincount(chk, weights=hard_bits[var], minlength=M).astype(int) % 2
            log(f"    final failing checks {np.flatnonzero(sy2).tolist()}; duplicate edges {len(chk) - len(set(zip(chk.tolist(), var.tolist())))}")
            log(f"    raw syndrome {len(fails)}: part1 {int((fails < 3240).sum())} part2 {int((fails >= 3240).sum())} first {fails[:12].tolist()}")
            idx = np.arange(nldpc, dtype=float)
            pos = bit_deinterleave(idx, nldpc, rate, mod, BITS[mod]).astype(int)  # codeword bit -> llr slot
            bad = pos[(llr < 0).astype(np.int8) != hard_bits]
            cell_bad = np.bincount(bad // 2, minlength=fec_cells)
            hist = np.add.reduceat(cell_bad, np.arange(0, fec_cells, 300))
            fl = (llr < 0).astype(np.int8) != hard_bits
            log(f"    |LLR| at flipped bits: median {np.median(np.abs(llr[fl])):.2f} vs all {np.median(np.abs(llr)):.2f}; flipped info/part1/part2 = {int(fl[:2160].sum())}/{int(fl[2160:5400].sum())}/{int(fl[5400:].sum())}")
            log(f"    disagreeing bits per 300 cells: {hist.tolist()}")
        raw_err = int(((llr < 0).astype(np.int8) != hard_bits).sum())
        log(f"  {tag} block {b}: SNR~{snr:.1f} dB, LDPC {'OK' if w == 0 else 'FAIL'} iters={its} synd={w} flipped={raw_err}")
        nbch = p_fec[1]
        bch_ok = w == 0 and bch_remainder(hard_bits[:nbch], bch_generator(nldpc == 16200)) == 0
        log(f"    BCH {'OK' if bch_ok else 'FAIL'}")
        if not bch_ok and not a.force:
            print_alp(p, alp)
            alp = None
            continue
        info = bb_descramble(hard_bits[:kbch].copy())
        data = np.packbits(info).tobytes()
        bb = parse_bbp(data)
        log(f"    BBP: {bb}")
        print(f"PLP {p['id']} block {b}: {data.hex()}")
        payload = data[bb['hdr_len']:]
        # Packets may continue into the next block; the pointer gives the first start.
        if alp is not None:
            alp += payload
        elif bb["pointer"] != 8191 and bb["pointer"] < len(payload):
            alp = payload[bb["pointer"]:]
    print_alp(p, alp)


def print_alp(p, alp):
    if not alp:
        return
    for q in parse_alp(alp):
        log(f"    ALP off={q['off']} type={q['type']} pc={q['pc']} hm={q['hm']} len={q['length']}"
            f"{' TRUNC' if q['truncated'] else ''}: {q['payload'][:48].hex()}")
        if q["type"] == 4 and q["sig"][:1] == b"\x01" and not q["truncated"]:
            for pid, src, dst in parse_lmt(q["payload"]):
                log(f"    LMT PLP {pid} {src} -> {dst}")
        if q["type"] == 0 and q["pc"] == 0 and not q["truncated"] and len(q["payload"]) >= 28:
            u = parse_ipv4_udp(q["payload"])
            if u:
                log(f"    UDP {u['src']} -> {u['dst']} len={len(u['data'])}")
                print(f"UDP {p['id']} {u['src']} {u['dst']} {u['data'].hex()}")


if __name__ == "__main__":
    main()
