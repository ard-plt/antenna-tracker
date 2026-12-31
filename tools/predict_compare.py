#!/usr/bin/env python3
"""Straight-line against turn-aware prediction, both run by the firmware's own C++ code.

  pio run -e native
  python3 tools/predict_compare.py                      # made-up flights
  python3 tools/predict_compare.py track1.csv ...       # recorded ones, e.g. tools/sitl_track.py

A track is "t_s,east,north,up,ve,vn,vu" (m, m/s, home at 0,0), 10 Hz or faster, and counts as the
truth. The tool turns it into telemetry: --rate, velocity and position noise, 250 ms link delay,
0-100 ms jitter and 5% lost messages. After every fix it asks both predictors where the plane is
0.2, 1, 2 and 3 s later. A turn = more than 3 deg/s; "turn starts/ends" = it changes in between.
Needs numpy.
"""
import argparse
import math
import os
import subprocess
import sys

import numpy as np

PROGRAM = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), ".pio", "build", "native", "program")
LATENCY_MS = 250
AGES_MS = (200, 1000, 2000, 3000)
TURN = math.radians(3.0)
KINDS = ("straight", "steady turn", "turn starts/ends")


def made_up(wind, seed, secs=600.0, v=22.0, dt=0.05):
    """Fixed wing with a 45 deg/s roll rate: straight legs and turns of random bank and length."""
    g = np.random.default_rng(seed)
    n = int(secs / dt)
    out = np.zeros((n, 7))
    e, nn, hdg, bank, want, until = 200.0, 300.0, 0.0, 0.0, 0.0, 0.0
    for i in range(n):
        t = i * dt
        if t >= until:
            if want == 0.0:
                home = math.atan2(-e, 400.0 - nn) - hdg       # turn back toward the field
                side = 1.0 if math.sin(home) > 0 else -1.0
                want, until = side * math.radians(g.uniform(15, 50)), t + g.uniform(3, 15)
            else:
                want, until = 0.0, t + g.uniform(3, 15)
        step = math.radians(45) * dt
        bank += max(-step, min(step, want - bank))
        hdg += 9.81 * math.tan(bank) / v * dt
        ve, vn = v * math.sin(hdg) + wind, v * math.cos(hdg)
        out[i] = t, e, nn, 100.0, ve, vn, 0.0
        e, nn = e + ve * dt, nn + vn * dt
    return out


def compare(track, rate, vel_noise, seed=1):
    g = np.random.default_rng(seed)
    t = track[:, 0]
    at = lambda x: np.stack([np.interp(x, t, track[:, j]) for j in range(1, 7)], axis=-1)
    tm = np.arange(t[0] + 0.5, t[-1] - 4.0, 1.0 / rate)
    tm = tm[g.random(len(tm)) > 0.05]
    rx = tm + LATENCY_MS / 1000.0 + g.uniform(0.0, 0.1, len(tm))
    z = at(tm)
    z[:, :3] += g.normal(0, 0.3, (len(tm), 3))
    z[:, 3:] = np.round(z[:, 3:] + g.normal(0, vel_noise, (len(tm), 3)), 2)
    rows = "\n".join(f"{a * 1000:.0f},{b * 1000:.0f}," + ",".join(f"{x:.3f}" for x in r)
                     for a, b, r in zip(tm, rx, z)) + "\n"
    res = subprocess.run([PROGRAM, "replay", str(LATENCY_MS), *map(str, AGES_MS)], input=rows,
                         capture_output=True, text=True, check=True).stdout
    got = np.array([[float(x) for x in r.split(",")] for r in res.splitlines()]).reshape(len(tm), len(AGES_MS), 2, 2)
    when = rx[:, None] + np.array(AGES_MS) / 1000.0
    truth = at(when)
    err = np.linalg.norm(got - truth[:, :, None, :2], axis=3)                  # fix, age, predictor
    az = lambda p: np.arctan2(p[..., 0], p[..., 1])
    ang = np.degrees(np.abs((az(got) - az(truth)[:, :, None] + np.pi) % (2 * np.pi) - np.pi))
    ang[np.linalg.norm(truth[:, :, :2], axis=2) < 150.0] = np.nan              # azimuth means little close by
    crs = np.unwrap(np.arctan2(track[:, 4], track[:, 5]))
    wrate = np.gradient(np.convolve(np.pad(crs, 5, mode="edge"), np.ones(11) / 11, "valid"), t)
    is_turn = np.abs(wrate) > TURN
    cum = np.concatenate([[0], np.cumsum(is_turn)])
    i0 = np.searchsorted(t, tm)[:, None]
    i1 = np.minimum(np.searchsorted(t, when), len(t) - 1)
    part = (cum[i1 + 1] - cum[i0]) / (i1 + 1 - i0)
    return err, ang, np.where(part < 0.05, 0, np.where(part > 0.95, 1, 2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tracks", nargs="*")
    ap.add_argument("--rate", type=float, default=5.0, help="position messages per second")
    ap.add_argument("--vel-noise", type=float, default=0.15, help="m/s, each axis")
    a = ap.parse_args()
    if not os.path.exists(PROGRAM):
        sys.exit("build the host program first: pio run -e native")
    todo = [(os.path.basename(p), np.loadtxt(p, delimiter=",")) for p in a.tracks] or \
           [(f"made up, wind {w} m/s", made_up(w, s)) for s, w in enumerate((0, 8))]
    runs = [(name, *compare(tr, a.rate, a.vel_noise)) for name, tr in todo]
    print(f"{a.rate:g} Hz, velocity noise {a.vel_noise:g} m/s. Error in metres (RMS), straight-line -> turn-aware")
    head = "".join(f"{x / 1000:>17.1f} s" for x in AGES_MS)
    print(f"{'after the last fix:':32s}{head}")
    cell = lambda e: f"{math.sqrt(np.mean(e[:, 0] ** 2)):7.1f} -> {math.sqrt(np.mean(e[:, 1] ** 2)):5.1f}  "
    for name, err, _, _ in runs:
        print(f"{name:32s}" + "".join(f"{cell(err[:, i]):>19s}" for i in range(len(AGES_MS))))
    err, ang, kind = (np.concatenate([r[i] for r in runs]) for i in (1, 2, 3))
    print("all together")
    for k, label in enumerate(KINDS):
        print(f"  {label:30s}" + "".join(f"{cell(err[kind[:, i] == k, i]) if (kind[:, i] == k).any() else '-':>19s}" for i in range(len(AGES_MS))))
    print("azimuth error, 95% below (deg)  " + "".join(
        f"{'%7.1f -> %5.1f  ' % tuple(np.nanpercentile(ang[:, i], 95, axis=0)):>19s}" for i in range(len(AGES_MS))))


if __name__ == "__main__":
    main()
