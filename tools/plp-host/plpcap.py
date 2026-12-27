#!/usr/bin/env python3
"""Drive AT+PLPCAP on the BPSTuner and save the raw dump.

    plpcap.py --offset-us 44000 [--tune 33] [--port /dev/ttyACM0] -o cap.txt

Waits for an `L1 OK` line (track locked, L1-Detail known), then asks for one
capture and writes every line from `PLPCAP begin` to `PLPCAP end` to the
output file (plus the log lines leading up to it, prefixed `#`).
"""
import argparse, os, select, sys, termios, time, tty


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    a = termios.tcgetattr(fd)
    a[3] &= ~termios.ECHO
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


class Lines:
    def __init__(self, fd):
        self.fd, self.buf = fd, b""

    def get(self, timeout):
        end = time.time() + timeout
        while b"\n" not in self.buf:
            left = end - time.time()
            if left <= 0:
                return None
            r, _, _ = select.select([self.fd], [], [], left)
            if r:
                try:
                    self.buf += os.read(self.fd, 65536)
                except BlockingIOError:
                    pass
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode("ascii", "replace").rstrip("\r")


def send(fd, cmd):
    data = (cmd + "\r\n").encode()
    for _ in range(200):
        try:
            os.write(fd, data)
            return
        except BlockingIOError:
            time.sleep(0.05)
    raise RuntimeError(f"port not writable: {cmd}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--offset-us", type=int, required=True)
    ap.add_argument("--tune", type=int, help="AT+TUNE channel first")
    ap.add_argument("--wait-ok", type=int, default=2, help="L1 OKs to see before capturing")
    ap.add_argument("--timeout", type=float, default=600)
    ap.add_argument("--words", type=int, default=0, help="trim the window (6.25 Msps samples); 0 = all")
    ap.add_argument("-n", "--count", type=int, default=1, help="captures to take (one file each)")
    ap.add_argument("-o", "--out", required=True, help="output file; with -n >1, '{i}' is replaced by the index")
    a = ap.parse_args()

    fd = open_port(a.port)
    rd = Lines(fd)
    time.sleep(0.5)
    send(fd, "AT+LOG=2")
    if a.tune is not None:
        send(fd, f"AT+TUNE={a.tune}")
    send(fd, "AT+PLP=1")
    t0 = time.time()
    n_ok, asked, out = 0, False, []
    done = 0
    while time.time() - t0 < a.timeout and done < a.count:
        l = rd.get(5)
        if l is None:
            continue
        if not l.startswith("PLPCAP d "):
            print(l, file=sys.stderr)
        if l.startswith("L1 OK"):
            n_ok += 1
            if n_ok >= a.wait_ok and not asked:
                send(fd, f"AT+PLPCAP={a.offset_us},{a.words}")
                asked = True
                print(">> AT+PLPCAP sent", file=sys.stderr)
        begun = any(x.startswith("PLPCAP begin") for x in out)
        if l.startswith(("PLPSF", "PLP ", "PLPTAB")) and not begun:
            out.append("# " + l)
        if l.startswith("PLPCAP") or (begun and l.startswith(("PLPSF", "PLP ", "PLPTAB"))):
            out.append(l)
        if l.startswith("PLPCAP end"):
            path = a.out.replace("{i}", str(done)) if a.count > 1 else a.out
            with open(path, "w") as f:
                f.write("\n".join(out) + "\n")
            nd = sum(1 for x in out if x.startswith("PLPCAP d "))
            print(f"wrote {path}: {nd} data lines", file=sys.stderr)
            done += 1
            # keep the table lines for the next file; ask again right away
            out = [x for x in out if x.startswith("# ")]
            if done < a.count:
                send(fd, f"AT+PLPCAP={a.offset_us},{a.words}")
        if l.startswith("PLPCAP retry"):
            print(l, file=sys.stderr)
    print(f"{done}/{a.count} captures", file=sys.stderr)


if __name__ == "__main__":
    main()
