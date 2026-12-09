#!/usr/bin/env python3
"""Field-test logger (Phase 6): the tracker's TRK lines + link quality -> one CSV.

  mavlink-router --UDP 14570--> tracker_console.py --> ESP32
                 --UDP 14571--> field_log.py  <-- tracker text (pipe)

  python3 tools/tracker_console.py --serial /dev/ttyUSB0 \\
      | python3 tools/field_log.py --mav udpin:127.0.0.1:14571 --out flight1.csv

One row per TRK line, with the newest values of:
  * SiK RADIO_STATUS: rssi / remrssi / noise / remnoise (raw 0-255 and ~dBm),
    rxerrors, fixed. This is the 868 MHz link, independent of the 5.8 GHz video.
  * GLOBAL_POSITION_INT: aircraft lat/lon/relative alt (to plot the track later)
  * pointing error: angle between where the head points and the firmware target
Lines are passed through to stdout, so you still see everything.
Notes: stdin is the pipe, so marks go through a file instead (--mark-file):
every line appended to it, e.g. `echo "antenna swapped" >> marks.txt` from
another terminal, lands in the next CSV row's note column.

The 5.8 GHz wfb-ng RSSI is not in MAVLink; note it from wfb-cli or the OSD in
the field notes (docs/field-tests/TEMPLATE.md). Ctrl-C ends and prints a summary.
Needs: pip install pymavlink
"""
import argparse
import csv
import math
import os
import re
import sys
import threading
import time

TRK = re.compile(r"TRK az=([\d.]+) el=([-\d.]+) d=(\d+) age=(\d+) src=(\w+) st=(\w+)"
                 r"(?: mode=(\w+))?(?: pan=([-\d.]+) head_az=([\d.]+) head_el=([-\d.]+))?")

FIELDS = ["wall_time", "az", "el", "dist_m", "fix_age_ms", "src", "st", "mode", "pan", "head_az",
          "head_el", "point_err_deg", "rssi", "remrssi", "noise", "remnoise", "rssi_dbm",
          "remrssi_dbm", "rxerrors", "fixed", "radio_age_s", "ac_lat", "ac_lon", "ac_rel_alt_m",
          "note"]


def sik_dbm(raw):
    # SiK firmware: dBm ~= raw / 1.9 - 127
    return round(raw / 1.9 - 127.0, 1)


def angle_deg(az1, el1, az2, el2):
    d = math.radians
    c = (math.sin(d(el1)) * math.sin(d(el2))
         + math.cos(d(el1)) * math.cos(d(el2)) * math.cos(d(az1 - az2)))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


class MavWatcher(threading.Thread):
    """Keeps the latest RADIO_STATUS and aircraft position. Never sends anything."""

    def __init__(self, url):
        super().__init__(daemon=True)
        from pymavlink import mavutil
        self.conn = mavutil.mavlink_connection(url, source_system=254, input=True)
        self.lock = threading.Lock()
        self.radio = None
        self.radio_t = 0.0
        self.pos = None

    def run(self):
        while True:
            msg = self.conn.recv_match(type=["RADIO_STATUS", "GLOBAL_POSITION_INT"], blocking=True,
                                       timeout=1.0)
            if msg is None:
                continue
            with self.lock:
                if msg.get_type() == "RADIO_STATUS":
                    self.radio = msg
                    self.radio_t = time.time()
                else:
                    self.pos = msg

    def snapshot(self):
        with self.lock:
            return self.radio, self.radio_t, self.pos


def summary(rows):
    tracked = [r for r in rows if r["st"] == "TRACK" and r["mode"] in ("TRACKING", None, "")]
    print(f"\nfield_log: {len(rows)} rows, {len(tracked)} while tracking", file=sys.stderr)
    errs = sorted(r["point_err_deg"] for r in tracked if r["point_err_deg"] != "")
    if errs:
        print(f"  pointing error p50 {errs[len(errs) // 2]:.2f}  p95 {errs[int(0.95 * (len(errs) - 1))]:.2f}"
              f"  max {errs[-1]:.2f} deg (max includes slews right after `track`)", file=sys.stderr)
    buckets = {}
    for r in tracked:
        if r["remrssi_dbm"] == "":
            continue
        b = int(r["dist_m"] // 500) * 500
        buckets.setdefault(b, []).append(r["remrssi_dbm"])
    if buckets:
        print("  SiK remote RSSI (air side) by distance:", file=sys.stderr)
        for b in sorted(buckets):
            v = buckets[b]
            print(f"    {b:5d}-{b + 500:<5d} m  mean {sum(v) / len(v):6.1f} dBm  min {min(v):6.1f}  "
                  f"({len(v)} rows)", file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mav", default="udpin:127.0.0.1:14571",
                    help="MAVLink source for RADIO_STATUS/position ('' = none)")
    ap.add_argument("--out", default=time.strftime("field_%Y%m%d_%H%M%S.csv"))
    ap.add_argument("--mark-file", help="lines appended to this file become notes in the CSV")
    args = ap.parse_args()

    mav = None
    if args.mav:
        mav = MavWatcher(args.mav)
        mav.start()
    mark_pos = 0
    if args.mark_file:
        open(args.mark_file, "a").close()
        mark_pos = os.path.getsize(args.mark_file)

    rows = []
    print(f"field_log: writing {args.out}", file=sys.stderr)
    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        try:
            for line in sys.stdin:
                sys.stdout.write(line)
                sys.stdout.flush()
                m = TRK.search(line)
                if not m:
                    continue
                row = {k: "" for k in FIELDS}
                row.update(wall_time=f"{time.time():.3f}", az=float(m[1]), el=float(m[2]),
                           dist_m=float(m[3]), fix_age_ms=int(m[4]), src=m[5], st=m[6], mode=m[7] or "")
                if m[8] is not None:
                    row.update(pan=float(m[8]), head_az=float(m[9]), head_el=float(m[10]))
                    row["point_err_deg"] = round(angle_deg(row["head_az"], row["head_el"], row["az"],
                                                           min(max(row["el"], 0.0), 90.0)), 2)
                if mav:
                    radio, radio_t, pos = mav.snapshot()
                    if radio is not None:
                        row.update(rssi=radio.rssi, remrssi=radio.remrssi, noise=radio.noise,
                                   remnoise=radio.remnoise, rssi_dbm=sik_dbm(radio.rssi),
                                   remrssi_dbm=sik_dbm(radio.remrssi), rxerrors=radio.rxerrors,
                                   fixed=radio.fixed, radio_age_s=round(time.time() - radio_t, 1))
                    if pos is not None:
                        row.update(ac_lat=pos.lat * 1e-7, ac_lon=pos.lon * 1e-7,
                                   ac_rel_alt_m=pos.relative_alt * 1e-3)
                if args.mark_file and os.path.getsize(args.mark_file) > mark_pos:
                    with open(args.mark_file) as mf:
                        mf.seek(mark_pos)
                        row["note"] = " | ".join(x.strip() for x in mf.read().splitlines() if x.strip())
                        mark_pos = mf.tell()
                w.writerow(row)
                f.flush()
                rows.append(row)
        except KeyboardInterrupt:
            pass
    summary(rows)


if __name__ == "__main__":
    main()
