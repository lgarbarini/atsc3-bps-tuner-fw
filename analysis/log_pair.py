#!/usr/bin/env python3
"""Log /dev/ttyACM0 and /dev/ttyACM1 on one host clock, then plot.

One port is the BPS receiver (+PPSDIFF / 1s lines). The other is NMEA from
the GPS. Picocom captures of the two ports do not share a clock; this
script stamps every line with time.time_ns() so a fix can be paired to
the PPS sample that arrived nearest it.

USB CDC ignores baud. 9600 matches the NMEA captures. DTR is raised so the
BPS firmware emits its log banner.

    python3 analysis/log_pair.py --station LAT,LON
    python3 analysis/log_pair.py --station LAT,LON --seconds 600
    python3 analysis/log_pair.py --station LAT,LON --plot analysis/out/pair-.../raw.log

Stop a live run with Ctrl-C. The raw log is flushed every line, and the
CSV and plots are written when the run ends.

A pair is kept when its ATSC timestamp sits closer than --time-slack
(default 1 s) to the GPS timestamp, after removing the live offset.
"""

from __future__ import annotations

import argparse
import math
import os
import select
import signal
import termios
import time
from datetime import datetime, timezone
from pathlib import Path

from bpslog import distance_m, nmea_deg, rmc_utc
from plot_stability import plot_clock, pps_from_text

HERE = Path(__file__).resolve().parent
STATION: tuple[float, float] = (0.0, 0.0)  # transmitter lat, lon; set by --station
# Linux TIOCMBIS. Asserted so the BPS CDC logger sees DTR.
TIOCMBIS = getattr(termios, "TIOCMBIS", 0x5416)
TIOCM_DTR = getattr(termios, "TIOCM_DTR", 0x002)
TIOCM_RTS = getattr(termios, "TIOCM_RTS", 0x004)


def baud_const(baud: int) -> int:
    name = f"B{baud}"
    if not hasattr(termios, name):
        raise SystemExit(f"unsupported baud {baud}")
    return getattr(termios, name)


def open_port(path: str, baud: int) -> int:
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    speed = baud_const(baud)
    attrs[4] = speed
    attrs[5] = speed
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    import fcntl

    bits = bytearray(4)
    val = TIOCM_DTR | TIOCM_RTS
    bits[0] = val & 0xFF
    fcntl.ioctl(fd, TIOCMBIS, bits)
    return fd


def classify(text: str) -> str:
    if text.startswith("+PPSDIFF"):
        return "pps"
    if text.startswith("$") and "RMC" in text[:7]:
        return "rmc"
    if text.startswith("$") and "GGA" in text[:7]:
        return "gga"
    if text.startswith("1s ") or text.startswith("L1 ") or text.startswith("--- BPS"):
        return "bps"
    if text.startswith("$"):
        return "nmea"
    return "other"


def parse_rmc(text: str) -> dict | None:
    body = text.strip().split("*", 1)[0]
    fields = body.split(",")
    if len(fields) < 10 or fields[2] != "A" or not fields[3] or not fields[5] or not fields[9]:
        return None
    try:
        return {
            "utc": rmc_utc(fields[1], fields[9]),
            "date": fields[9],
            "tod": fields[1],
            "lat": nmea_deg(fields[3], fields[4]),
            "lon": nmea_deg(fields[5], fields[6]),
            "speed_m_s": float(fields[7] or 0.0) * 0.514444,
        }
    except ValueError:
        return None


def parse_gga(text: str) -> dict | None:
    body = text.strip().split("*", 1)[0]
    fields = body.split(",")
    if len(fields) < 10 or fields[6] in ("", "0") or not fields[2] or not fields[4]:
        return None
    try:
        info = {
            "lat": nmea_deg(fields[2], fields[3]),
            "lon": nmea_deg(fields[4], fields[5]),
            "sats": int(fields[7]) if fields[7] else None,
            "hdop": float(fields[8]) if fields[8] else None,
            "alt_m": float(fields[9]) if fields[9] else None,
        }
        if fields[1]:
            info["tod"] = fields[1]
    except ValueError:
        return None
    return info


def iter_raw(path: Path):
    with path.open(errors="replace") as fh:
        for line in fh:
            if not line.strip() or line.startswith("#"):
                continue
            host, _dev, text = line.rstrip("\n").split(",", 2)
            yield int(host), text


def _within_slack(delta: float, offset: float, slack_s: float) -> bool:
    """True when delta is closer than slack_s to offset.

    Compared in whole microseconds. A missed PPS lands on an integer second,
    and the fractional parts wander by about a microsecond, so a difference
    that rounds onto the slack is a different second.
    """
    return round(abs(delta - offset) * 1_000_000.0) < round(slack_s * 1_000_000.0)


def _mark_timestamps(rows: list[dict], slack_s: float) -> None:
    """Flag pairs whose ATSC and GPS timestamps are a second or more apart.

    The two clocks differ by a constant (leap seconds plus the station's
    sub-second bias). The constant is the median TAI−GPS of pairs that were
    read about a second apart, so a dumped backlog does not set it. A pair
    is kept when it is closer than slack_s to that constant.
    """
    live: list[float] = []
    for i, row in enumerate(rows):
        row["tai_minus_gps"] = None
        row["time_ok"] = None
        row["time_offset"] = None
        if row.get("utc") is None or i == 0:
            continue
        gap = (row["host_ns"] - rows[i - 1]["host_ns"]) / 1e9
        if 0.5 <= gap <= 1.5:
            live.append(row["tai"] - row["utc"])
    pool = live or [r["tai"] - r["utc"] for r in rows if r.get("utc") is not None]
    if not pool:
        return
    pool.sort()
    offset = pool[len(pool) // 2]
    for row in rows:
        if row.get("utc") is None:
            continue
        delta = row["tai"] - row["utc"]
        row["tai_minus_gps"] = delta
        row["time_offset"] = offset
        row["time_ok"] = _within_slack(delta, offset, slack_s)


def position_rows(rows: list[dict]) -> list[dict]:
    """Fixes used for range. A failed timestamp check drops the row.

    When the log has no GPS time at all, host-age pairing stands.
    """
    saw_time = any(r.get("time_ok") is not None for r in rows)
    kept = []
    for row in rows:
        if row["range_m"] is None:
            continue
        if saw_time and row.get("time_ok") is not True:
            continue
        kept.append(row)
    return kept


def correlate(path: Path, fix_age_s: float, time_slack_s: float = 1.0) -> list[dict]:
    """Pair each PPSDIFF with the newest GPS fix no older than fix_age_s."""
    fix: dict | None = None
    rows: list[dict] = []
    nmea_date: str | None = None
    for host_ns, text in iter_raw(path):
        kind = classify(text)
        if kind == "rmc":
            parsed = parse_rmc(text)
            if parsed:
                nmea_date = parsed["date"]
                if fix:
                    parsed.setdefault("alt_m", fix.get("alt_m"))
                    parsed.setdefault("hdop", fix.get("hdop"))
                    parsed.setdefault("sats", fix.get("sats"))
                parsed["host_ns"] = host_ns
                fix = parsed
        elif kind == "gga":
            parsed = parse_gga(text)
            if not parsed:
                continue
            if fix is None:
                fix = {"host_ns": host_ns, "utc": None, "speed_m_s": None}
            tod = parsed.pop("tod", None)
            fix.update(parsed)
            if tod:
                fix["tod"] = tod
                if nmea_date:
                    try:
                        fix["utc"] = rmc_utc(tod, nmea_date)
                    except ValueError:
                        fix["utc"] = None
                else:
                    # Time of day only, until an RMC supplies the date.
                    fix["utc"] = None
            fix["host_ns"] = host_ns
        elif kind == "pps":
            pps = pps_from_text(text)
            if pps is None:
                continue
            age = None
            used = None
            if fix and fix.get("lat") is not None:
                age = (host_ns - fix["host_ns"]) / 1e9
                if 0 <= age <= fix_age_s:
                    used = fix
            row = {
                "host_ns": host_ns,
                "tai": pps.tai,
                "diff_ns": pps.diff_ns,
                "gap_ms": pps.gap_ms,
                "fix_age_s": age if used else None,
                "utc": used.get("utc") if used else None,
                "tod": used.get("tod") if used and used.get("utc") is None else None,
                "lat": used["lat"] if used else None,
                "lon": used["lon"] if used else None,
                "alt_m": used.get("alt_m") if used else None,
                "speed_m_s": used.get("speed_m_s") if used else None,
                "hdop": used.get("hdop") if used else None,
                "sats": used.get("sats") if used else None,
            }
            if used:
                row["range_m"] = distance_m(used["lat"], used["lon"], STATION[0], STATION[1])
            else:
                row["range_m"] = None
            rows.append(row)
    if nmea_date:
        for row in rows:
            if row.get("utc") is None and row.get("tod"):
                try:
                    row["utc"] = rmc_utc(row["tod"], nmea_date)
                except ValueError:
                    pass
    _mark_timestamps(rows, time_slack_s)
    return rows


def _linreg(xs: list[float], ys: list[float]) -> tuple[float, float] | None:
    n = len(xs)
    if n < 3:
        return None
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    syy = sum((y - my) ** 2 for y in ys)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    if sxx <= 0 or syy <= 0:
        return None
    return sxy / sxx, sxy / math.sqrt(sxx * syy)


def stats_text(rows: list[dict], time_slack_s: float = 1.0) -> str:
    lines = ["Paired BPS / GPS log"]
    if not rows:
        lines.append("No +PPSDIFF lines.")
        return "\n".join(lines) + "\n"
    diffs = [r["diff_ns"] for r in rows]
    t0 = rows[0]["tai"]
    xs = [r["tai"] - t0 for r in rows]
    n = len(rows)
    mx = sum(xs) / n
    my = sum(diffs) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, diffs)) / sxx if sxx else 0.0
    resid = [y - (my + slope * (x - mx)) for x, y in zip(xs, diffs)]
    rms = math.sqrt(sum(r * r for r in resid) / n)
    burst = sum(
        1 for i in range(1, min(len(rows), 30))
        if rows[i]["host_ns"] - rows[i - 1]["host_ns"] < 200_000_000
    )
    if burst >= 2:
        lines.append(
            f"{burst + 1} PPS lines at the start were already buffered in the port "
            "and share one read time. The host stamp is when the line was read."
        )
    tai_steps = [rows[i]["tai"] - rows[i - 1]["tai"] for i in range(1, n)]
    tai_bad = sum(1 for step in tai_steps if abs(step - 1.0) > 0.5)
    lines.append(
        f"PPS timestamps {n - 1 - tai_bad}/{max(n - 1, 0)} step by 1 s "
        f"(±0.5 s). {tai_bad} do not."
    )
    checked = [r for r in rows if r.get("time_ok") is not None]
    ok = [r for r in checked if r["time_ok"]]
    if checked:
        offset = checked[0]["time_offset"]
        lines.append(
            f"ATSC TAI − GPS UTC is {offset:.3f} s on the live samples. "
            f"{len(ok)}/{len(checked)} pairs are within {time_slack_s:.0f} s of that. "
            f"{len(checked) - len(ok)} rejected."
        )
    else:
        lines.append("No GPS time was present, so the ATSC and GPS timestamps were not compared.")
    paired = position_rows(rows)
    host_paired = sum(1 for r in rows if r["range_m"] is not None)
    lines.append(f"PPS samples {n}   host-paired with a fix {host_paired}   kept {len(paired)}")
    unchecked = sum(1 for r in rows if r["range_m"] is not None and r.get("time_ok") is None)
    if unchecked and checked:
        lines.append(f"{unchecked} pairs had a position but no GPS time, so they were left out.")
    lines.append(f"ATSC span {rows[-1]['tai'] - t0:.0f} s")
    lines.append(f"ext-int mean {my/1e6:.3f} ms   slope {slope:.2f} ppb   scatter {rms/1e3:.2f} µs")
    if paired:
        ranges = [r["range_m"] for r in paired]
        lines.append(
            f"Range to KBVO-CD {min(ranges)/1000:.3f}–{max(ranges)/1000:.3f} km "
            f"(span {max(ranges) - min(ranges):.0f} m)"
        )
        # Time slope removed so a stationary clock walk is not called a range effect.
        detrended = []
        range_x = []
        for r in paired:
            x = r["tai"] - t0
            detrended.append(r["diff_ns"] - slope * x)
            range_x.append(r["range_m"])
        fit = _linreg(range_x, detrended)
        span = max(ranges) - min(ranges)
        span_ns = span / 299_792_458.0 * 1e9
        lines.append(
            f"That span is {span_ns:.0f} ns of path. Residual scatter is {rms/1e3:.1f} µs."
        )
        if fit and span >= 30:
            slope_m, corr = fit
            lines.append(
                f"detrended PPS vs range: {slope_m:.2f} ns/m   corr {corr:.3f}   "
                f"geometric slope {-1e9 / 299_792_458.0:.2f} ns/m"
            )
        else:
            lines.append(
                "Range span is inside GPS wander, so no path-delay slope is fitted. "
                "A drive of a kilometre or more is the measurement."
            )
    else:
        if host_paired:
            lines.append("No pair passed the timestamp check, so range was not computed.")
        else:
            lines.append("No GPS fix fell within the pairing window of a PPS sample.")
    return "\n".join(lines) + "\n"


def write_csv(rows: list[dict], path: Path) -> None:
    header = (
        "host_unix,tai,diff_ns,gap_ms,fix_age_s,gps_utc,tai_minus_gps_s,time_ok,"
        "lat,lon,alt_m,speed_m_s,hdop,sats,range_m"
    )
    lines = [header]
    for r in rows:
        def cell(key: str, fmt: str | None = None) -> str:
            val = r.get(key)
            if val is None:
                return ""
            return format(val, fmt) if fmt else str(val)

        host = r["host_ns"] / 1e9
        lines.append(",".join([
            f"{host:.6f}",
            f"{r['tai']:.9f}",
            str(r["diff_ns"]),
            str(r["gap_ms"]),
            cell("fix_age_s", ".3f"),
            cell("utc", ".3f"),
            cell("tai_minus_gps", ".3f"),
            "" if r.get("time_ok") is None else ("1" if r["time_ok"] else "0"),
            cell("lat", ".8f"),
            cell("lon", ".8f"),
            cell("alt_m", ".1f"),
            cell("speed_m_s", ".3f"),
            cell("hdop", ".2f"),
            cell("sats"),
            cell("range_m", ".2f"),
        ]))
    path.write_text("\n".join(lines) + "\n")


def plot_pair(rows: list[dict], path: Path) -> None:
    from plot_stability import _begin, _frame, _legend, _nice_ticks, _poly

    if len(rows) < 2:
        return
    t0 = rows[0]["host_ns"] / 1e9
    residual = [((r["host_ns"] / 1e9 - t0) / 60.0, r["diff_ns"] / 1e6) for r in rows]
    ranged = [
        ((r["host_ns"] / 1e9 - t0) / 60.0, r["range_m"] / 1000.0)
        for r in position_rows(rows)
    ]
    width, height = 1040, 720 if ranged else 420
    svg = _begin(width, height)
    box1 = (78, 46, 1000, 320)
    xs = [p[0] for p in residual]
    ys = [p[1] for p in residual]
    xlim = (min(xs), max(xs) if max(xs) > min(xs) else min(xs) + 1)
    ylim = (min(ys) - 0.02, max(ys) + 0.02)
    _frame(
        svg, box1, "GPSDO residual while both ports were logging",
        "Minutes from the first PPS", "ext-int (ms)",
        xlim, ylim, _nice_ticks(*xlim), _nice_ticks(*ylim),
    )
    _poly(svg, box1, residual, "#1f4e79", xlim, ylim)
    if ranged:
        box2 = (78, 400, 1000, 660)
        rxs = [p[0] for p in ranged]
        rys = [p[1] for p in ranged]
        rlim = (min(rys) - 0.02, max(rys) + 0.02)
        _frame(
            svg, box2, "Distance from KBVO-CD at the paired GPS fix",
            "Minutes from the first PPS", "range (km)",
            xlim, rlim, _nice_ticks(*xlim), _nice_ticks(*rlim),
        )
        _poly(svg, box2, ranged, "#c45911", xlim, rlim)
        _legend(svg, 800, 416, [("#1f4e79", "PPS residual"), ("#c45911", "range")])
    svg.append("</svg>")
    path.write_text("\n".join(svg))


def finalize(raw_path: Path, out_dir: Path, fix_age_s: float, time_slack_s: float = 1.0) -> None:
    rows = correlate(raw_path, fix_age_s, time_slack_s)
    write_csv(rows, out_dir / "paired.csv")
    text = stats_text(rows, time_slack_s)
    (out_dir / "stats.txt").write_text(text)
    plot_pair(rows, out_dir / "pair.svg")
    print(text, end="")
    print(f"wrote {out_dir / 'paired.csv'}")
    print(f"wrote {out_dir / 'pair.svg'}")
    from plot_stability import load_pps

    pps = load_pps(raw_path)
    if len(pps) >= 8:
        report = plot_clock({"capture": pps}, out_dir, stem="capture")
        print("\n".join(report))
        print(f"wrote {out_dir / 'capture_adev.svg'}")
        print(f"wrote {out_dir / 'capture_residual.svg'}")


def capture(ports: list[str], baud: int, seconds: float, out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    raw_path = out_dir / "raw.log"
    fds: dict[int, str] = {}
    opened = []
    try:
        for port in ports:
            fd = open_port(port, baud)
            fds[fd] = port
            opened.append(fd)
    except OSError as exc:
        for fd in opened:
            os.close(fd)
        raise SystemExit(f"could not open serial port: {exc}") from exc

    stop = {"flag": False}

    def _stop(_sig, _frame):
        stop["flag"] = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    bufs = {fd: b"" for fd in fds}
    seen_role: dict[str, str] = {}
    counts = {"pps": 0, "fix": 0, "lines": 0}
    start = time.time_ns()
    last_beat = start
    print(f"logging {' '.join(ports)} at {baud} baud -> {raw_path}")
    print("Ctrl-C to stop and plot")
    with raw_path.open("w", buffering=1) as raw:
        raw.write(f"# log_pair baud={baud} start_ns={start}\n")
        try:
            while not stop["flag"]:
                if seconds and (time.time_ns() - start) / 1e9 >= seconds:
                    break
                try:
                    ready, _, _ = select.select(list(fds), [], [], 0.5)
                except InterruptedError:
                    break
                for fd in ready:
                    try:
                        chunk = os.read(fd, 4096)
                    except BlockingIOError:
                        continue
                    if not chunk:
                        continue
                    bufs[fd] += chunk
                    while b"\n" in bufs[fd]:
                        blob, bufs[fd] = bufs[fd].split(b"\n", 1)
                        text = blob.decode("utf-8", "replace").strip("\r")
                        if not text:
                            continue
                        host = time.time_ns()
                        dev = Path(fds[fd]).name
                        raw.write(f"{host},{dev},{text}\n")
                        counts["lines"] += 1
                        kind = classify(text)
                        if kind == "pps":
                            counts["pps"] += 1
                        elif kind in ("rmc", "gga"):
                            counts["fix"] += 1
                        role = {"pps": "bps", "bps": "bps", "rmc": "nmea", "gga": "nmea", "nmea": "nmea"}.get(kind)
                        if role and seen_role.get(dev) != role:
                            seen_role[dev] = role
                            print(f"{fds[fd]} is {role}")
                now = time.time_ns()
                if now - last_beat > 30_000_000_000:
                    last_beat = now
                    print(
                        f"  {counts['lines']} lines, {counts['pps']} pps, "
                        f"{counts['fix']} nmea  ({(now - start) / 1e9:.0f} s)"
                    )
        finally:
            for fd in fds:
                os.close(fd)
    print(f"stopped after {(time.time_ns() - start) / 1e9:.1f} s, {counts['lines']} lines")


def default_out() -> Path:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return HERE / "out" / f"pair-{stamp}"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--station", required=True, metavar="LAT,LON", help="transmitter coordinates, decimal degrees")
    ap.add_argument("--ports", nargs="+", default=["/dev/ttyACM0", "/dev/ttyACM1"])
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--seconds", type=float, default=0, help="stop after N seconds; 0 waits for Ctrl-C")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--plot", type=Path, default=None, help="plot an existing raw.log and exit")
    ap.add_argument("--fix-age", type=float, default=2.0, help="max age of a GPS fix paired to a PPS, seconds")
    ap.add_argument(
        "--time-slack", type=float, default=1.0,
        help="reject a pair at least this far from the live ATSC−GPS offset, seconds",
    )
    args = ap.parse_args()
    global STATION
    lat, lon = args.station.split(",")
    STATION = (float(lat), float(lon))
    if args.plot:
        finalize(args.plot, args.plot.parent, args.fix_age, args.time_slack)
        return
    out = args.out or default_out()
    capture(args.ports, args.baud, args.seconds, out)
    finalize(out / "raw.log", out, args.fix_age, args.time_slack)


if __name__ == "__main__":
    main()
