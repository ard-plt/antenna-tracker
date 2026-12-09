#!/usr/bin/env python3
"""Phase 6 bench test without hardware: every scenario through the firmware's own
application code (host harness `program feed`, simulated motors and hall sensors),
with pass/fail checks. Cases run in parallel, about 95 s in total.

  python3 tools/bench_test.py            # builds the host harness first
  python3 tools/bench_test.py --only overhead,drift --keep-logs /tmp/bench

Pointing error = angle between where the head points (head_az/head_el) and the
firmware's own target (az, el clamped to the tilt range), while TRACKING and the
target is valid. It measures the motion side: homing, cable wrap, axis lag,
overhead strategy. The first 3 s after `track`, the overhead pass (plus 1 s after it) and
the 3 s after a dropout ends are reported apart from the steady tracking numbers.
The math side (target vs. truth) is covered by the unit tests
and the Phase 2 SITL checks.
"""
import argparse
import math
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROGRAM = os.path.join(ROOT, ".pio", "build", "native", "program")
SIM = os.path.join(ROOT, "tools", "sim_plane.py")
TRK = re.compile(r"^t=([\d.]+) TRK az=([\d.]+) el=([-\d.]+) d=(\d+) age=(\d+) src=(\w+) st=(\w+) "
                 r"mode=(\w+)(?: pan=([-\d.]+) head_az=([\d.]+) head_el=([-\d.]+))?")
TIME = re.compile(r"^t=([\d.]+) ")

OVERHEAD_EL = 75.0          # config.h OVERHEAD_EL_DEG
SETTLE_S = 3.0              # after `track`: the head is still slewing onto the target

# name: (scenario, sim seconds, extra commands, checks)
CASES = {
    "circle":   ("circle", 70, [], {"track": True}),
    "overhead": ("overhead", 92, [], {"track": True, "overhead": True}),
    "flyaway":  ("flyaway", 60, [], {"track": True}),
    "dropout":  ("dropout", 62, [], {"track": True, "hold": True}),
    "drift":    ("flyaway", 30, ["goto 300 0@9", "set slip_pan 2@13", "goto 30 0@14",
                                 "set slip_pan 15@19", "goto 300 0@20", "goto 60 0@25"],
                 {"drift": True}),
    "battery":  ("circle", 26, ["set vbat 9.0@15", "home@24"], {"battery": True}),
    "persist":  ("circle", 14, ["set latency 300@9", "north 15@9", "save@10", "config@11",
                                "trackerpos 40.001 30.001 101.5@12", "status@13"],
                 {"persist": True}),
}


def angle_deg(az1, el1, az2, el2):
    d = math.radians
    c = (math.sin(d(el1)) * math.sin(d(el2))
         + math.cos(d(el1)) * math.cos(d(el2)) * math.cos(d(az1 - az2)))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def pct(values, p):
    if not values:
        return float("nan")
    v = sorted(values)
    return v[min(len(v) - 1, int(p / 100.0 * len(v)))]


def run_case(name, log_dir):
    scenario, secs, extra, checks = CASES[name]
    cmds = ["home", "track@8"] if "track" in checks or name == "battery" else ["home"]
    if name == "persist":
        cmds = ["home"]
    args = [sys.executable, SIM, "--scenario", scenario, "--out", "-", "--parked", "8",
            "--duration", str(secs)]
    for c in cmds + extra:
        args += ["--cmd", c]
    sim = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    fw = subprocess.run([PROGRAM, "feed", "100"], stdin=sim.stdout, capture_output=True, text=True)
    sim.wait()
    out = fw.stdout
    if log_dir:
        with open(os.path.join(log_dir, f"{name}.log"), "w") as f:
            f.write(out)
    return name, evaluate(name, checks, out.splitlines())


def evaluate(name, checks, lines):
    res = {"ok": True, "notes": []}

    def need(cond, msg):
        if not cond:
            res["ok"] = False
            res["notes"].append("FAIL " + msg)

    text = "\n".join(lines)
    need("OK homed" in text, "homing did not finish")
    need("crc_err=0" in lines[-1] if lines else False, "CRC errors or no END line")

    track_t = None
    out_err, in_err, reacq_err, hold_moves = [], [], [], 0
    last_hold_head = None
    cone_end_t = -1e9   # end of the last overhead pass
    hold_end_t = -1e9   # fixes came back after a HOLD
    prev_mode = None
    for ln in lines:
        if 'CMD "track"' in ln:
            track_t = float(TIME.match(ln)[1])
        if "INFO overhead pass done" in ln:
            cone_end_t = float(TIME.match(ln)[1])
        m = TRK.match(ln)
        if not m or m[9] is None:
            continue
        t, az, el, st, mode = float(m[1]), float(m[2]), float(m[3]), m[7], m[8]
        head_az, head_el = float(m[10]), float(m[11])
        if prev_mode == "HOLD" and mode == "TRACKING":
            hold_end_t = t
        prev_mode = mode
        if mode == "HOLD":
            if last_hold_head and angle_deg(*last_hold_head, head_az, head_el) > 0.05:
                hold_moves += 1
            last_hold_head = (head_az, head_el)
        else:
            last_hold_head = None
        if mode != "TRACKING" or st != "TRACK" or track_t is None or t < track_t + SETTLE_S:
            continue
        e = angle_deg(head_az, head_el, az, min(max(el, 0.0), 90.0))
        if el >= OVERHEAD_EL - 3.0 or t < cone_end_t + 1.0:   # pass + leaving it
            in_err.append(e)
        elif t < hold_end_t + SETTLE_S:                       # catching up after a dropout
            reacq_err.append(e)
        else:
            out_err.append(e)

    if checks.get("track"):
        need("FAULT" not in text, "unexpected FAULT: " + next((l for l in lines if "FAULT" in l), ""))
        need(len(out_err) > 50, f"too few tracking samples ({len(out_err)})")
        p95, mx = pct(out_err, 95), max(out_err or [float("nan")])
        res["notes"].append(f"error p50 {pct(out_err, 50):.2f}  p95 {p95:.2f}  max {mx:.2f} deg "
                            f"({len(out_err)} samples)")
        need(p95 < 1.0, f"p95 error {p95:.2f} >= 1.0 deg")
        need(mx < 3.0, f"max error {mx:.2f} >= 3.0 deg")
    if checks.get("overhead"):
        need("INFO overhead pass" in text, "no overhead pass seen")
        mx = max(in_err or [float("nan")])
        res["notes"].append(f"overhead cone: max error {mx:.1f} deg ({len(in_err)} samples), "
                            + ("pan turned early" if "early" in text else "no early turn"))
        need(mx < 20.0, f"overhead max error {mx:.1f} >= 20 deg")
    if checks.get("hold"):
        need(" mode=HOLD" in text, "dropout never reached HOLD")
        need(hold_moves == 0, f"head moved {hold_moves}x while in HOLD")
        res["notes"].append("HOLD reached, head still during HOLD" if hold_moves == 0 else "")
        mx = max(reacq_err or [0.0])
        res["notes"].append(f"re-acquire after HOLD: max error {mx:.1f} deg, settled within {SETTLE_S:.0f} s")
    if checks.get("drift"):
        corr = next((l for l in lines if "DRIFT pan" in l), None)
        need(corr is not None and "corrected" in corr, "2 deg slip not corrected")
        need("FAULT pan drift" in text, "15 deg slip did not FAULT")
        if corr:
            res["notes"].append(corr.split(" ", 1)[1])
    if checks.get("battery"):
        need("WARN battery low" in text, "no low-battery warning")
        need("FAULT battery cutoff" in text, "no cutoff FAULT")
        need("ERR battery below cutoff" in text, "home not refused after cutoff")
        last_st = next((l for l in reversed(lines) if " ST mode=" in l), "")
        need(" en=0 " in last_st, "drivers still enabled")
    if checks.get("persist"):
        need("OK saved" in text, "save failed")
        need(re.search(r"CFG latency\s+300", text) is not None, "latency not 300 in config")
        need("STATUS tracker src=manual 40.0010000" in text, "trackerpos not used")
        need("CFG all saved" in text, "config shows unsaved after save")
    res["notes"] = [n for n in res["notes"] if n]
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", help="comma-separated case names: " + ",".join(CASES))
    ap.add_argument("--keep-logs", metavar="DIR", help="write each case's output here")
    ap.add_argument("--no-build", action="store_true", help="skip `pio run -e native`")
    args = ap.parse_args()

    if not args.no_build:
        # `pio test` overwrites the program binary, so always rebuild it.
        subprocess.run(["pio", "run", "-e", "native", "-s"], cwd=ROOT, check=True)
    names = args.only.split(",") if args.only else list(CASES)
    log_dir = args.keep_logs or tempfile.mkdtemp(prefix="bench_")
    os.makedirs(log_dir, exist_ok=True)
    longest = max(CASES[n][1] for n in names)
    print(f"running {len(names)} cases in parallel (~{longest + 3} s), logs in {log_dir}", flush=True)

    with ThreadPoolExecutor(max_workers=len(names)) as ex:
        results = dict(ex.map(lambda n: run_case(n, log_dir), names))

    failed = 0
    for n in names:
        r = results[n]
        failed += not r["ok"]
        print(f"{'PASS' if r['ok'] else 'FAIL'}  {n:9s} " + ("\n" + " " * 16).join(r["notes"] or ["-"]))
    print(f"\n{len(names) - failed}/{len(names)} passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
