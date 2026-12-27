#!/usr/bin/env python3
"""Decode one PLP from every frame of a continuous 6.912 Msps SC16 recording.

    airraw rec.p12 20 593000000 10 1572864     # airraw/: Airspy, 12-bit packed, to RAM
    p12sc16.py rec.p12 rec.sc16
    plpiq.py rec.sc16 --conj --table cap.txt --plp 16

The L1-Detail table comes from an `AT+PLPCAP` dump of the same station
(--table). Each frame goes through plpdec's decoder. One summary line per frame,
with the UDP packets found; -o keeps the full decoder output.
"""
import argparse, contextlib, functools, io, pathlib, re, sys, time

import numpy as np

import plpdec as d

for _n in ("ldpc_H", "fi_perm", "prbs_bits", "bch_generator"):
    setattr(d, _n, functools.lru_cache(None)(getattr(d, _n)))

FS = d.SYS_HZ
LAG, WIN, SPACING = 2304, 540, 4023  # bootstrap CP delay, window, symbol 0->1 spacing


def bootstrap(x):
    """(sample of the symbol-0 CP start, pair metric) of the best bootstrap in x."""
    p = np.cumsum(np.conj(x[:-LAG]) * x[LAG:], dtype=np.complex128)
    e = np.cumsum(np.abs(x) ** 2, dtype=np.float64)
    c = p[WIN:] - p[:-WIN]
    ea = e[WIN:] - e[:-WIN]
    n = len(c)
    m = np.abs(c) / (np.sqrt(ea[:n] * ea[LAG:LAG + n]) + 1e-12)
    pair = np.minimum(m[:-SPACING], m[SPACING:])
    i = int(np.argmax(pair))
    # middle of the plateau, less half its width, is the CP start to within the GI search
    top = np.flatnonzero(pair[max(i - 400, 0):i + 400] > 0.95 * pair[i]) + max(i - 400, 0)
    return int(top.mean()), float(pair[i])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec")
    ap.add_argument("--table", required=True)
    ap.add_argument("--plp", type=int, default=16)
    ap.add_argument("--start", type=float, default=0.0, help="seconds to skip")
    ap.add_argument("--limit", type=float, default=0.0, help="stop after this many seconds of work")
    ap.add_argument("--conj", action="store_true", help="spectrally inverted recording (Airspy)")
    ap.add_argument("--forward", action="store_true",
                    help="time each frame from its own bootstrap (PLPs early in the frame)")
    ap.add_argument("--iters", type=int, default=60)
    ap.add_argument("-o", "--out", help="directory for the per-frame decoder output")
    a = ap.parse_args()
    raw = np.memmap(a.rec, dtype="<i2", mode="r").reshape(-1, 2)

    def iq(s, n):
        r = np.asarray(raw[s:s + n], dtype=np.float32)
        z = (r[:, 0] + 1j * r[:, 1]).astype(np.complex64)
        return np.conj(z) if a.conj else z

    tab = d.load_dump(a.table)
    g = [d.subframe_geom(s) for s in tab["sf"]]
    n_pre = int(tab["l1b"]["pre_nsym"])
    pre = tab["pre"]
    exs = int(tab["l1b"]["exs"]) if tab["l1b"]["flm"] == "0" else 0
    T = d.BOOT_SAMPLES + n_pre * (int(pre["fft"]) + int(pre["gi"])) + sum(
        s["nsym"] * (s["fft"] + s["gi"] + exs) for s in g)
    if tab["l1b"]["flm"] == "1":
        assert len(g) == 1 or int(pre["fft"]) > 0
    p = next(q for q in tab["plp"] if int(q["id"]) == a.plp)
    sf = g[int(p["sf"])]
    total = sum(int(q["size"]) for q in tab["plp"] if q["sf"] == p["sf"])
    sl = sf["fft"] + sf["gi"] + exs
    base = T - sum(s["nsym"] * (s["fft"] + s["gi"] + exs) for s in g[int(p["sf"]):])
    f0 = max(int(int(p["start"]) / total * sf["nsym"]) - 2, 0)
    f1 = min(int((int(p["start"]) + int(p["size"])) / total * sf["nsym"]) + 2, sf["nsym"])
    lo, hi = base + f0 * sl - 1000, base + f1 * sl + 1000

    t0 = time.time()
    pos = int(a.start * FS)
    p0, met = bootstrap(iq(pos, T + 20000))
    boot = pos + p0
    print(f"frame {T / FS * 1e3:.4f} ms, first bootstrap at {boot / FS:.4f} s metric {met:.3f}, "
          f"window symbols {f0}..{f1 - 1}", flush=True)
    d.resample_to_system = lambda x, hz: x
    d.mix_words = lambda w: w
    # USB gaps make frames in the recording shorter than T, so each frame is timed
    # backwards from the bootstrap that follows it (best for PLPs late in the frame).
    ldpc, seen = d.ldpc_decode, []

    def ldpc_known(llr, *x, **kw):
        """Skip BP when the LLRs already match a codeword decoded before (padding blocks)."""
        tot = np.abs(llr).sum()
        for cw in seen:
            if np.abs(llr[(llr < 0) != (cw == 1)]).sum() < 0.05 * tot:
                return cw, 0, 0
        cw, its, w = ldpc(llr, *x, **kw)
        if w == 0:
            seen.insert(0, cw)
            del seen[8:]
        return cw, its, w

    d.ldpc_decode = ldpc_known
    step = int(0.3 * T)
    while boot + int(0.8 * T) + step < len(raw):
        if a.limit and time.time() - t0 > a.limit:
            print(f"time limit: resume with --start {(boot - 5000) / FS:.4f}")
            break
        # next bootstrap: normally 0.9..1 frame on; keep looking if a gap took it
        s = boot + int(0.8 * T)
        met = 0.0
        while s + step + 10000 < len(raw):
            q, met = bootstrap(iq(s, step + 10000))
            if met > 0.5:
                break
            s += step
        if met <= 0.5:
            break
        nxt = s + q
        cp = iq(nxt, WIN + LAG)
        cfo = float(np.angle(np.vdot(cp[:WIN], cp[LAG:])) * FS / (2 * np.pi * LAG))
        o0 = boot if a.forward else nxt - T  # nxt - T: where it would have started without gaps
        lost, boot = T - (nxt - boot), nxt
        seg = iq(o0 + lo, min(hi, T + 2000) - lo)
        dump = dict(tab, words=seg)
        dump["hdr"] = dict(tab["hdr"], work_hz=str(FS), peak_rel=str(-lo), cfo=str(cfo))
        d.load_dump = lambda path, dump=dump: dump
        so, se = io.StringIO(), io.StringIO()
        sys.argv = ["plpdec", "-", "--plp", str(a.plp), "--iters", str(a.iters)]
        with contextlib.redirect_stdout(so), contextlib.redirect_stderr(se):
            d.main()
        o, e = so.getvalue(), se.getvalue()
        t = nxt / FS
        if a.out:
            pathlib.Path(a.out).mkdir(exist_ok=True)
            (pathlib.Path(a.out) / f"t{t:09.4f}.txt").write_text(e + o)
        snr = re.search(r"SNR~([\d.-]+)", e)
        er = re.search(r"symbols (\[.*?\]) fail", e)
        udp = [l for l in o.splitlines() if l.startswith("UDP")]
        print(f"t={t:.4f} met={met:.2f} lost={lost / FS * 1e3:.1f}ms cfo={cfo:.0f} snr={snr and snr[1]} "
              f"erased={er[1] if er else '-'} ok={e.count('BCH OK')} fail={e.count('BCH FAIL')} "
              f"alp={e.count('ALP off')} {' | '.join(udp)}", flush=True)


if __name__ == "__main__":
    main()
