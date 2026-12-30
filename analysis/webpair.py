#!/usr/bin/env python3
"""Live BPS / GPS NMEA correlation in the browser (Web Serial), stdlib only.

For setups where Linux cannot see both ports, such as Crostini: leave the
GPSDO attached to the host and let Chrome read it. The BPS receiver can be
read by Chrome too, or by this server from a Linux serial port.

    python3 analysis/webpair.py            # then open http://localhost:8765

Every line is stamped on this machine's clock and written to
analysis/out/web-<time>/raw.log, in the format `log_pair.py --plot` reads.
Allan deviation and residual plots are redrawn every minute with
`plot_stability.py`.

    python3 analysis/webpair.py --resume              # newest capture
    python3 analysis/webpair.py --resume analysis/out/web-<time>
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import termios
import threading
import time
import tty
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from bpslog import rmc_utc

HERE = Path(__file__).resolve().parent
TAI_RE = re.compile(r"(?:\bTAI=|\btai=|^\+TIME: )(\d{9,})\.(\d+)")

lock = threading.Lock()
state = {"bps": deque(maxlen=14), "nmea": deque(maxlen=8), "pairs": deque(maxlen=20),
         "rmc": None, "bridge": "closed", "plot": "no plot yet", "note": "", "count": {"bps": 0, "nmea": 0, "pairs": 0}}
cfg: dict = {}
raw = None
csv = None


def ingest(src: str, text: str, host_ns: int) -> None:
    text = text.strip()
    if not text or src not in ("bps", "nmea"):
        return
    with lock:
        raw.write(f"{host_ns},{src},{text}\n")
        state[src].append(text)
        state["count"][src] += 1
        if src == "nmea":
            f = text.split("*", 1)[0].split(",")
            if f[0].endswith("RMC") and len(f) > 9 and f[2] == "A":
                try:
                    state["rmc"] = (host_ns, rmc_utc(f[1], f[9]))
                except ValueError:
                    pass
            return
        # L1 OK lines carry the frame's time, not the current time.
        if not text.startswith(("1s ", "+PPSDIFF", "+TIME")):
            return
        m = TAI_RE.search(text)
        if not m or not state["rmc"] or int(m[1]) < 1_000_000_000:
            return
        rmc_ns, utc = state["rmc"]
        age = (host_ns - rmc_ns) / 1e9
        if not 0 <= age < 2:
            return
        tai = int(m[1]) + float("0." + m[2])
        offset = (tai - cfg["leap"]) - (utc + age)
        kind = text.split()[0].rstrip(":,")
        clock = datetime.fromtimestamp(utc, timezone.utc).strftime("%H:%M:%S")
        state["pairs"].append({"kind": kind, "tai": f"{tai:.3f}", "utc": clock,
                               "age": round(age, 3), "offset": round(offset, 3)})
        state["count"]["pairs"] += 1
        csv.write(f"{host_ns},{kind},{tai:.9f},{utc:.3f},{age:.3f},{offset:.3f}\n")


def restore(out: Path) -> None:
    """Reload counts and recent lines from an earlier run of this capture."""
    log, pairs = out / "raw.log", out / "pairs.csv"
    if log.exists():
        with log.open(errors="replace") as fh:
            for line in fh:
                parts = line.rstrip("\n").split(",", 2)
                if len(parts) == 3 and parts[1] in ("bps", "nmea"):
                    state[parts[1]].append(parts[2])
                    state["count"][parts[1]] += 1
    if pairs.exists():
        with pairs.open() as fh:
            state["count"]["pairs"] = max(sum(1 for _ in fh) - 1, 0)


def plotter(out: Path, every_s: float) -> None:
    """Redraw the plots in a child process so serial timestamps do not stall."""
    cmd = [sys.executable, str(HERE / "plot_stability.py"), str(out / "raw.log"),
           "--out-dir", str(out), "--stem", "live"]
    while True:
        run = subprocess.run(cmd, capture_output=True, text=True)
        with lock:
            if run.returncode:
                state["plot"] = (run.stderr.strip().splitlines() or ["plot failed"])[-1]
            else:
                state["plot"] = f"plots updated {time.strftime('%H:%M:%S')}"
        time.sleep(every_s)


def keep_bridged() -> None:
    """Reopen the Linux port after an unplug or reset."""
    while True:
        if cfg["want_bridge"] and state["bridge"] != "open":
            state["note"] = bridge()
        time.sleep(2)


def port_holders(path: str) -> list[str]:
    real, out = os.path.realpath(path), []
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            if any(os.path.realpath(fd) == real for fd in (proc / "fd").iterdir()):
                out.append(f"{(proc / 'comm').read_text().strip()} (pid {proc.name})")
        except OSError:
            continue
    return out


def bridge() -> str:
    with lock:
        if state["bridge"] == "open":
            return "already open"
        holders = port_holders(cfg["port"])
        if holders:
            return f"{cfg['port']} is in use by {', '.join(holders)}; close it first"
        try:
            fd = os.open(cfg["port"], os.O_RDWR | os.O_NOCTTY)
            tty.setraw(fd)
        except (OSError, termios.error) as exc:
            return str(exc)
        state["bridge"] = "open"
        cfg["want_bridge"] = True
        (cfg["out"] / "bridge").touch()

    def reader() -> None:
        buf = b""
        try:
            while chunk := os.read(fd, 4096):
                *lines, buf = (buf + chunk).split(b"\n")
                for line in lines:
                    ingest("bps", line.decode("utf-8", "replace"), time.time_ns())
        except OSError:
            pass
        finally:
            os.close(fd)
            state["bridge"] = "closed"

    threading.Thread(target=reader, daemon=True).start()
    return "open"


PAGE = """<!doctype html><meta charset=utf-8><title>BPS / NMEA</title>
<style>body{font:14px system-ui;margin:16px}pre{background:#f3f3f3;padding:8px;overflow:auto;height:13em}
td,th{padding:2px 12px;text-align:right;font-family:monospace}#big{font-size:28px}button{margin-right:8px}</style>
<h3>BPS vs GPS NMEA</h3>
<button onclick="serial('nmea')">Connect GPS NMEA (Chrome)</button>
<button onclick="serial('bps')">Connect BPS (Chrome)</button>
<button onclick="linux()">Read BPS from Linux __PORT__</button>
<div id=msg></div><p id=big>waiting for both streams</p>
<table id=pairs></table>
<div id=plot></div>
<img id=adev style="max-width:100%" hidden><img id=residual style="max-width:100%" hidden>
<pre id=stats></pre>
<h4>BPS</h4><pre id=bps></pre><h4>NMEA</h4><pre id=nmea></pre>
<script>
const $=id=>document.getElementById(id), say=t=>$('msg').textContent=t;
const post=(url,body)=>fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
let chain=Promise.resolve();
const ident=p=>{const i=p.getInfo(); return i.usbVendorId+':'+i.usbProductId};
async function serial(src,known){
  if(!navigator.serial) return say('No Web Serial: use Chrome and open this page as http://localhost');
  try{
    const port=known||await navigator.serial.requestPort(); await port.open({baudRate:9600});
    localStorage.setItem(src,ident(port));
    await port.setSignals({dataTerminalReady:true,requestToSend:true});
    say(src+' connected');
    const reader=port.readable.getReader(), dec=new TextDecoder(); let buf='';
    for(;;){
      const {value,done}=await reader.read(); if(done) break;
      const at=performance.now(), parts=(buf+dec.decode(value,{stream:true})).split('\\n'); buf=parts.pop();
      if(parts.length) chain=chain.then(()=>post('/line',{src,lines:parts,age_ms:performance.now()-at}))
        .catch(e=>say('server: '+e));
    }
    say(src+' disconnected');
  }catch(e){say(src+': '+e.message)}
}
async function linux(){say('BPS: '+await (await post('/bridge',{})).text())}
navigator.serial?.getPorts().then(ports=>{
  for(const src of ['nmea','bps']){
    const p=ports.find(p=>ident(p)===localStorage.getItem(src)); if(p) serial(src,p);
  }
});
function plots(){
  for(const k of ['adev','residual']){
    const im=new Image(); im.onload=()=>{$(k).src=im.src; $(k).hidden=false}; im.src='/plot/'+k+'.svg?'+Date.now();
  }
  fetch('/plot/stats.txt').then(r=>r.ok?r.text():'').then(t=>$('stats').textContent=t);
}
plots(); setInterval(plots,15000);
setInterval(async()=>{
  const s=await (await fetch('/state')).json();
  $('plot').textContent=`${s.count.bps} BPS lines, ${s.count.nmea} NMEA lines; Linux bridge ${s.bridge}; ${s.plot}`;
  for(const k of ['bps','nmea']) $(k).textContent=s[k].join('\\n');
  const p=s.pairs.slice().reverse();
  $('pairs').innerHTML='<tr><th>line<th>BPS TAI<th>GPS UTC<th>NMEA age s<th>BPS-37s minus GPS, s</tr>'+
    p.map(r=>`<tr><td>${r.kind}<td>${r.tai}<td>${r.utc}<td>${r.age}<td>${r.offset.toFixed(3)}</tr>`).join('');
  if(p.length){
    const o=p[0].offset, n=Math.round(o), edge=Math.abs(o-n)>0.35;
    $('big').textContent=`offset ${o.toFixed(3)} s: `+(edge?'too close to half a second to call':
      n===0?'whole second matches':`off by ${n} s`)+`  (${s.count.pairs} pairs)`;
    $('big').style.color=edge?'#b60':n===0?'#070':'#b00';
  }
},500);
</script>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args) -> None:
        pass

    def reply(self, body: str, ctype: str = "text/plain", code: int = 200) -> None:
        data = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def local(self) -> bool:
        return self.headers.get("Host", "").split(":")[0] in ("localhost", "127.0.0.1", "penguin.linux.test")

    def do_GET(self) -> None:
        if not self.local():
            return self.reply("forbidden", code=403)
        if self.path == "/state":
            with lock:
                body = json.dumps({k: list(v) if isinstance(v, deque) else v for k, v in state.items()})
            return self.reply(body, "application/json")
        name = self.path.split("?")[0]
        if name in ("/plot/adev.svg", "/plot/residual.svg", "/plot/stats.txt"):
            file = cfg["out"] / ("live_" + name.rsplit("/", 1)[1])
            if not file.exists():
                return self.reply("not yet", code=404)
            return self.reply(file.read_text(), "image/svg+xml" if name.endswith("svg") else "text/plain")
        self.reply(PAGE.replace("__PORT__", cfg["port"]), "text/html")

    def do_POST(self) -> None:
        # Requiring JSON keeps other web pages from posting here without a preflight.
        if not self.local() or self.headers.get("Content-Type") != "application/json":
            return self.reply("forbidden", code=403)
        body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
        if self.path == "/bridge":
            return self.reply(bridge())
        host_ns = time.time_ns() - int(body.get("age_ms", 0) * 1e6)
        for line in body.get("lines", []):
            ingest(body.get("src"), line, host_ns)
        self.reply("ok")


def main() -> None:
    global raw, csv
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--http", type=int, default=8765)
    ap.add_argument("--port", default="/dev/ttyACM0", help="Linux serial port for the BPS receiver")
    ap.add_argument("--leap", type=int, default=37, help="TAI - UTC in seconds")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--resume", nargs="?", const="latest", help="append to a capture (default: newest)")
    ap.add_argument("--bridge", action="store_true", help="read the BPS port from Linux at start")
    ap.add_argument("--plot-every", type=float, default=60, help="seconds between plots")
    args = ap.parse_args()
    out = args.out or HERE / "out" / f"web-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}"
    if args.resume == "latest":
        runs = sorted((HERE / "out").glob("web-*/raw.log"))
        if not runs:
            raise SystemExit("no earlier capture to resume")
        out = runs[-1].parent
    elif args.resume:
        out = Path(args.resume)
        if not (out / "raw.log").exists():
            raise SystemExit(f"no raw.log in {out}")
    out.mkdir(parents=True, exist_ok=True)
    cfg.update(port=args.port, leap=args.leap, out=out,
               want_bridge=args.bridge or (out / "bridge").exists())
    restore(out)
    raw = (out / "raw.log").open("a", buffering=1)
    csv = (out / "pairs.csv").open("a", buffering=1)
    if not csv.tell():
        csv.write("host_ns,line,tai,gps_utc,nmea_age_s,offset_s\n")
    server = ThreadingHTTPServer(("127.0.0.1", args.http), Handler)
    threading.Thread(target=keep_bridged, daemon=True).start()
    threading.Thread(target=plotter, args=(out, args.plot_every), daemon=True).start()
    print(f"http://localhost:{args.http}   logging to {out}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
