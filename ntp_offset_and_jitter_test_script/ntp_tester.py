#!/usr/bin/env python3
"""
NTP server comparison monitor.

Queries the device under test (DUT, the ESP32) and several reference servers in rounds and
logs every reply to CSV. The client's own clock error cancels out in two ways:

  * DUT - reference: both measured in the same round against the same client clock
  * DUT residual:    DUT offset minus a linear fit over the whole run (removes the client
                     clock's offset and drift; what is left is jitter seen by the client)

Usage:
  python ntp_tester.py                          # 30 min run with the defaults below
  python ntp_tester.py --duration 600 --interval 2
  python ntp_tester.py --analyze documents/ntp_monitor_V5_hardening.csv   # re-evaluate a CSV
"""

import argparse
import csv
import math
import os
import socket
import statistics as st
import sys
import time
from collections import defaultdict, deque
from datetime import datetime

import ntplib

# --------------------------------------------------------------------------- configuration
DUT = "172.16.3.35"
REFERENCES = [
    "time.cloudflare.com",
    "time.google.com",
    "0.de.pool.ntp.org",
    "1.de.pool.ntp.org",
]
INTERVAL = 5          # s between rounds
DURATION = 1800       # s
TIMEOUT = 2           # s per query
SPIKE_US = 500        # DUT residual above this counts as a spike
DELAY_FILTER_US = 150  # DUT samples slower than median delay + this are left out of the filtered RMS
KOD_BACKOFF = 64      # s an address is left alone after a Kiss-o'-Death
TIMEOUT_BAN_COUNT = 3  # consecutive timeouts before an address is benched ...
TIMEOUT_BAN = 300      # ... for this many s
# Pool names: every address DNS returns is collected and queried round-robin, so each pool
# server only sees a fraction of the queries. A single pool server polled every 5 s answers
# with KoD RATE and then goes silent (seen in a run on 2026-11-29).
IS_POOL = lambda host: "pool.ntp.org" in host
SPARK_WIDTH = 50

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DOC_DIR = os.path.join(SCRIPT_DIR, "documents")
CSV_FILE = os.path.join(DOC_DIR, "ntp_monitor.csv")
PLOT_FILE = os.path.join(DOC_DIR, "ntp_offset.png")

CSV_HEADER = ["timestamp", "server", "offset_ms", "delay_ms", "stratum",
              "round", "ip", "leap", "status"]


# --------------------------------------------------------------------------- helpers
def pct(values, p):
    """Percentile with linear interpolation (p in 0..100)."""
    if not values:
        return float("nan")
    s = sorted(values)
    k = (len(s) - 1) * p / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def linfit(xs, ys):
    """Least squares y = a + b*x; returns (a, b)."""
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx else 0.0
    return my - b * mx, b


def resolve(host):
    """Resolve a host name to one IPv4 address (None on failure)."""
    try:
        return socket.gethostbyname(host)
    except OSError:
        return None


def resolve_all(host):
    """All IPv4 addresses DNS returns for host (empty list on failure)."""
    try:
        return sorted({ai[4][0] for ai in socket.getaddrinfo(host, 123, socket.AF_INET, socket.SOCK_DGRAM)})
    except OSError:
        return []


class AddressPicker:
    """Chooses the address to query per server: fixed for normal hosts, round-robin over all
    known addresses for pool names; addresses that sent KoD or keep timing out are benched."""

    def __init__(self):
        self.known = defaultdict(list)       # host -> addresses seen so far
        self.benched = {}                    # ip -> time.time() until which it is skipped
        self.timeouts = defaultdict(int)     # ip -> consecutive timeouts
        self.next = defaultdict(int)         # host -> round-robin index

    def pick(self, host):
        if IS_POOL(host):
            for ip in resolve_all(host):
                if ip not in self.known[host]:
                    self.known[host].append(ip)
        elif not self.known[host]:
            ip = resolve(host)
            if ip:
                self.known[host].append(ip)
        now = time.time()
        usable = [ip for ip in self.known[host] if self.benched.get(ip, 0) <= now]
        if not usable:
            return None, bool(self.known[host])          # (no address, all benched?)
        ip = usable[self.next[host] % len(usable)]
        self.next[host] += 1
        return ip, False

    def report(self, ip, status):
        if status.startswith("kod"):
            self.benched[ip] = time.time() + KOD_BACKOFF
            self.timeouts[ip] = 0
        elif status == "timeout":
            self.timeouts[ip] += 1
            if self.timeouts[ip] >= TIMEOUT_BAN_COUNT:
                self.benched[ip] = time.time() + TIMEOUT_BAN
                self.timeouts[ip] = 0
        else:
            self.timeouts[ip] = 0


def sparkline(values, width=SPARK_WIDTH):
    """Auto-scaled unicode sparkline of the last `width` values (None = gap)."""
    blocks = " ▁▂▃▄▅▆▇█"
    vals = list(values)[-width:]
    valid = [v for v in vals if v is not None]
    if not valid:
        return ""
    lo, hi = min(valid), max(valid)
    span = (hi - lo) or 1.0
    out = []
    for v in vals:
        if v is None:
            out.append("·")
        else:
            out.append(blocks[1 + int((v - lo) / span * (len(blocks) - 2))])
    return "".join(out)


def clear_screen():
    os.system("cls" if os.name == "nt" else "clear")


# --------------------------------------------------------------------------- measurement
def query(client, host, ip):
    """One NTP query. Returns a dict for the CSV row."""
    ts = datetime.now().isoformat()
    row = {"timestamp": ts, "server": host, "ip": ip or "", "offset_ms": "", "delay_ms": "",
           "stratum": "", "leap": "", "status": ""}
    if ip is None:
        row["status"] = "dns"
        return row
    try:
        r = client.request(ip, version=4, timeout=TIMEOUT)
    except ntplib.NTPException:
        row["status"] = "timeout"
        return row
    except OSError as e:
        row["status"] = f"error:{e.__class__.__name__}"
        return row
    row.update(offset_ms=r.offset * 1000.0, delay_ms=r.delay * 1000.0,
               stratum=r.stratum, leap=r.leap)
    if r.stratum == 0:
        code = r.ref_id.to_bytes(4, "big").decode("ascii", "replace").strip("\x00 ")
        row["status"] = "kod:" + code
    elif r.leap == 3:
        row["status"] = "unsync"
    else:
        row["status"] = "ok"
    return row


def monitor(duration, interval, csv_file=CSV_FILE, plot_file=PLOT_FILE):
    servers = [DUT] + REFERENCES
    picker = AddressPicker()
    ips = {s: None for s in servers}    # last address used, for the live table
    client = ntplib.NTPClient()

    res = time.get_clock_info("time").resolution
    if res > 1e-5:
        print(f"WARNING: time.time() resolution is {res * 1e3:.1f} ms on this Python. "
              "Use Python 3.13+ on Windows for µs timestamps.")
        time.sleep(3)

    os.makedirs(os.path.dirname(os.path.abspath(csv_file)), exist_ok=True)
    f = open(csv_file, "w", newline="")
    writer = csv.DictWriter(f, fieldnames=CSV_HEADER)
    writer.writeheader()

    hist = {s: deque(maxlen=SPARK_WIDTH) for s in REFERENCES}  # DUT - ref per round
    last = {}
    counts = defaultdict(lambda: defaultdict(int))
    start = time.time()
    rnd = 0

    try:
        while time.time() - start < duration:
            t0 = time.time()
            rows = {}
            for s in servers:
                ip, all_benched = picker.pick(s)
                if all_benched:
                    row = {"timestamp": datetime.now().isoformat(), "server": s, "ip": "",
                           "offset_ms": "", "delay_ms": "", "stratum": "", "leap": "",
                           "status": "backoff"}
                else:
                    row = query(client, s, ip)
                    if ip:
                        picker.report(ip, row["status"])
                        ips[s] = ip
                row["round"] = rnd
                writer.writerow(row)
                counts[s][row["status"].split(":")[0]] += 1
                rows[s] = row
            f.flush()

            dut = rows[DUT]
            for s in REFERENCES:
                ok = dut["status"] == "ok" and rows[s]["status"] == "ok"
                hist[s].append(dut["offset_ms"] - rows[s]["offset_ms"] if ok else None)
            last = rows

            draw_live(servers, ips, last, hist, counts, time.time() - start, duration, rnd)
            rnd += 1
            time.sleep(max(0.0, interval - (time.time() - t0)))
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        f.close()

    print(f"\nData saved to: {csv_file}\n")
    analyze(csv_file, plot_file)


def draw_live(servers, ips, last, hist, counts, elapsed, duration, rnd):
    clear_screen()
    out = ["=" * 96,
           f"NTP COMPARISON MONITOR  |  {elapsed:5.0f}/{duration} s  ({elapsed / duration * 100:4.1f} %)"
           f"  |  round {rnd + 1}  |  DUT {DUT}",
           "=" * 96,
           f"{'server':22} {'ip':16} {'offset ms':>10} {'delay ms':>9} {'st':>3} "
           f"{'DUT-ref ms':>11}  {'ok/fail':>8}  status"]
    for s in servers:
        r = last.get(s, {})
        off = f"{r['offset_ms']:10.3f}" if r.get("status") == "ok" else f"{'---':>10}"
        dly = f"{r['delay_ms']:9.3f}" if r.get("status") == "ok" else f"{'---':>9}"
        diff = ""
        if s in hist and hist[s] and hist[s][-1] is not None:
            diff = f"{hist[s][-1]:+11.3f}"
        ok = counts[s]["ok"]
        fail = sum(v for k, v in counts[s].items() if k not in ("ok", "backoff"))
        out.append(f"{s:22} {ips[s] or '-':16} {off} {dly} {str(r.get('stratum', '')):>3} "
                   f"{diff:>11}  {ok:>4}/{fail:<3}  {r.get('status', '')}")
    out.append("-" * 96)
    out.append("DUT - reference, last rounds (auto-scaled per line):")
    for s in REFERENCES:
        valid = [v for v in hist[s] if v is not None]
        rng = f"{min(valid):+7.2f} .. {max(valid):+7.2f} ms" if valid else ""
        out.append(f"  {s:20} {sparkline(hist[s]):{SPARK_WIDTH}}  {rng}")
    out.append("=" * 96)
    out.append("Ctrl+C stops and writes the final statistics and plot.")
    print("\n".join(out))


# --------------------------------------------------------------------------- analysis
def load(path):
    """Returns {round_key: {server: row}} with float fields; works with old CSVs too."""
    rounds = defaultdict(dict)
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            status = r.get("status") or "ok"
            key = r.get("round") or r["timestamp"]   # old files: one timestamp per round
            r["status"] = status
            r["t"] = datetime.fromisoformat(r["timestamp"]).timestamp()
            if status == "ok":
                r["offset_ms"] = float(r["offset_ms"])
                r["delay_ms"] = float(r["delay_ms"])
            rounds[key][r["server"]] = r
    return [rounds[k] for k in sorted(rounds, key=lambda k: min(x["t"] for x in rounds[k].values()))]


def analyze(path, plot_path):
    rounds = load(path)
    servers = []
    for rd in rounds:
        for s in rd:
            if s not in servers:
                servers.append(s)
    dut = DUT if DUT in servers else servers[0]
    refs = [s for s in servers if s != dut]

    t_start = rounds[0][next(iter(rounds[0]))]["t"]
    t_end = rounds[-1][next(iter(rounds[-1]))]["t"]
    print("=" * 96)
    print(f"RESULTS  {os.path.basename(path)}  |  {len(rounds)} rounds over {(t_end - t_start) / 60:.1f} min"
          f"  |  DUT {dut}")
    print("=" * 96)

    # Per-server raw values (all against the client clock)
    print(f"\n{'server':22} {'n ok':>5} {'fail':>5} {'kod':>4} {'skip':>4} {'ips':>3}  {'delay med':>9}"
          f" {'p95':>8} {'max':>8} ms   {'offset min':>10} {'avg':>9} {'max':>9} ms")
    for s in servers:
        rows = [rd[s] for rd in rounds if s in rd]
        ok = [r for r in rows if r["status"] == "ok"]
        kod = sum(1 for r in rows if r["status"].startswith("kod"))
        skip = sum(1 for r in rows if r["status"] == "backoff")
        fail = len(rows) - len(ok) - skip
        nip = len({r.get("ip") for r in rows if r.get("ip")})
        head = f"{s:22} {len(ok):5} {fail:5} {kod:4} {skip:4} {nip:3}"
        if ok:
            d = [r["delay_ms"] for r in ok]
            o = [r["offset_ms"] for r in ok]
            print(f"{head}  {st.median(d):9.3f} {pct(d, 95):8.3f} {max(d):8.3f}"
                  f"      {min(o):10.3f} {st.mean(o):9.3f} {max(o):9.3f}")
        else:
            print(f"{head}  no valid replies")

    # DUT vs each reference in the same round
    print(f"\nDUT - reference (same round, client clock cancels):")
    print(f"{'reference':22} {'n':>5} {'median':>9} {'mean':>9} {'σ':>8} {'p5':>9} {'p95':>9} ms")
    diffs = {}
    for s in refs:
        pairs = [(rd[dut]["t"], rd[dut]["offset_ms"] - rd[s]["offset_ms"]) for rd in rounds
                 if dut in rd and s in rd and rd[dut]["status"] == "ok" and rd[s]["status"] == "ok"]
        diffs[s] = pairs
        if len(pairs) >= 2:
            v = [p[1] for p in pairs]
            print(f"{s:22} {len(v):5} {st.median(v):+9.3f} {st.mean(v):+9.3f} {st.pstdev(v):8.3f}"
                  f" {pct(v, 5):+9.3f} {pct(v, 95):+9.3f}")

    # DUT alone after removing the client clock's offset + linear drift
    dut_ok = [(rd[dut]["t"], rd[dut]["offset_ms"], rd[dut]["delay_ms"]) for rd in rounds
              if dut in rd and rd[dut]["status"] == "ok"]
    resid = []
    if len(dut_ok) >= 3:
        ts = [x[0] for x in dut_ok]
        a, b = linfit(ts, [x[1] for x in dut_ok])
        resid = [(t, (o - (a + b * t)) * 1000.0) for t, o, _ in dut_ok]   # µs
        r = [x[1] for x in resid]
        ar = [abs(x) for x in r]
        steps = [abs(r[i] - r[i - 1]) for i in range(1, len(r))]
        spikes = sum(1 for x in ar if x > SPIKE_US)
        print(f"\nDUT residual after removing the client clock (offset + drift {b * 1e3:+.1f} ppm):")
        print(f"  RMS {math.sqrt(st.mean([x * x for x in r])):7.1f} µs   p95 |r| {pct(ar, 95):7.1f} µs"
              f"   max |r| {max(ar):7.1f} µs   step median {st.median(steps):6.1f} µs"
              f"   spikes >{SPIKE_US} µs: {spikes}")
        # Robust view: a slow packet (queueing on the client or the LAN) is usually slow in one
        # direction only and shifts the offset by up to half its extra delay. NTP's clock filter
        # discards such samples by delay; do the same here.
        med = st.median(r)
        rsig = 1.4826 * st.median([abs(x - med) for x in r])
        dly = [x[2] for x in dut_ok]
        dcut = st.median(dly) + DELAY_FILTER_US / 1000.0
        rf = [x for x, d in zip(r, dly) if d <= dcut]
        print(f"  robust σ (MAD) {rsig:6.1f} µs   RMS of samples with delay ≤ median + {DELAY_FILTER_US} µs:"
              f" {math.sqrt(st.mean([x * x for x in rf])):6.1f} µs ({len(r) - len(rf)} slow samples dropped)")
        if len(r) > 2:
            print(f"  correlation delay ↔ residual {st.correlation(dly, r):+.2f}"
                  "  (strongly negative = outliers come from slow packets, not from the server)")
        print("  (upper bound: includes the client's own timestamp noise and clock wander)")
    print("=" * 96)

    plot(path, plot_path, rounds, servers, dut, refs, diffs, resid, t_start)


def plot(path, plot_path, rounds, servers, dut, refs, diffs, resid, t0):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed, skipping plot (pip install matplotlib)")
        return

    colors = dict(zip(servers, ["red", "blue", "green", "orange", "purple", "brown", "gray"]))
    fig, axes = plt.subplots(4, 1, figsize=(14, 14), sharex=True)
    fig.suptitle(f"NTP comparison  ({os.path.basename(path)}, DUT {dut})", fontsize=13, fontweight="bold")
    m = lambda t: (t - t0) / 60.0

    ax = axes[0]
    for s in servers:
        pts = [(rd[s]["t"], rd[s]["offset_ms"]) for rd in rounds if s in rd and rd[s]["status"] == "ok"]
        if pts:
            ax.plot([m(p[0]) for p in pts], [p[1] for p in pts], ".-", ms=2, lw=0.7,
                    color=colors[s], label=s)
    ax.set_ylabel("offset vs client [ms]")
    ax.set_title("Raw offsets (common trend = client clock)", fontsize=10)
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[1]
    for s in refs:
        pts = diffs.get(s, [])
        if pts:
            v = [p[1] for p in pts]
            ax.plot([m(p[0]) for p in pts], v, ".-", ms=2, lw=0.7, color=colors[s],
                    label=f"{s}  median {st.median(v):+.2f} ms")
    ax.axhline(0, color="black", lw=0.8)
    ax.set_ylabel("DUT - ref [ms]")
    ax.set_title("DUT minus reference (same round)", fontsize=10)
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.3)
    # keep single outliers from flattening the plot
    allv = [p[1] for s in refs for p in diffs.get(s, [])]
    if allv:
        lo, hi = pct(allv, 1), pct(allv, 99)
        pad = max(0.5, (hi - lo) * 0.3)
        ax.set_ylim(lo - pad, hi + pad)

    ax = axes[2]
    if resid:
        r = [x[1] for x in resid]
        ax.plot([m(x[0]) for x in resid], r, ".-", ms=2, lw=0.7, color=colors[dut])
        rms = math.sqrt(st.mean([x * x for x in r]))
        ax.set_title(f"DUT residual after removing client offset + drift  (RMS {rms:.1f} µs)", fontsize=10)
    ax.axhline(0, color="black", lw=0.8)
    ax.set_ylabel("residual [µs]")
    ax.grid(alpha=0.3)

    ax = axes[3]
    for s in servers:
        pts = [(rd[s]["t"], rd[s]["delay_ms"]) for rd in rounds if s in rd and rd[s]["status"] == "ok"]
        if pts:
            ax.plot([m(p[0]) for p in pts], [p[1] for p in pts], ".", ms=2, color=colors[s], label=s)
    ax.set_yscale("log")
    ax.set_ylabel("round-trip delay [ms]")
    ax.set_xlabel("time since start [min]")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.3, which="both")

    plt.tight_layout()
    plt.savefig(plot_path, dpi=150, bbox_inches="tight")
    plt.close()
    print(f"Plot saved: {plot_path}")


# --------------------------------------------------------------------------- main
def main():
    # A real console prints µ/σ/▁ fine; redirected output on Windows is cp1252 → replace, don't crash
    sys.stdout.reconfigure(errors="replace")
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--duration", type=int, default=DURATION, help="run length in s")
    p.add_argument("--interval", type=float, default=INTERVAL, help="s between rounds")
    p.add_argument("--out", metavar="CSV", default=CSV_FILE, help="CSV for a new run (plot goes next to it)")
    p.add_argument("--analyze", metavar="CSV", help="only evaluate an existing CSV")
    p.add_argument("--plot", metavar="PNG", help="plot file for --analyze (default: next to the CSV)")
    a = p.parse_args()

    if a.analyze:
        out = a.plot or os.path.splitext(a.analyze)[0].replace("ntp_monitor", "ntp_offset") + "_analysis.png"
        analyze(a.analyze, out)
    else:
        plot = a.plot or (PLOT_FILE if a.out == CSV_FILE else os.path.splitext(a.out)[0] + ".png")
        monitor(a.duration, a.interval, a.out, plot)


if __name__ == "__main__":
    main()
