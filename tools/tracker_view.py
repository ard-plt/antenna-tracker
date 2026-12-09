#!/usr/bin/env python3
"""Live picture of what the tracker is doing, drawn from its TRK lines.

Left:  top-down map, tracker in the middle, north up. Grey trail = where the
       aircraft has been, red line = where the pan axis points (the head's
       real angle once homed, else the target az).
Right: side view of the tilt axis (0-90 deg), aircraft at its elevation.

Feed it TRK lines on stdin, from the host harness or the real tracker:
  python3 tools/sim_plane.py --scenario circle --out - 2>/dev/null \
      | .pio/build/native/program feed 200 | python3 tools/tracker_view.py
  python3 tools/tracker_console.py --serial /dev/ttyUSB0 | python3 tools/tracker_view.py
Other lines are passed through to the terminal. Needs: pip install matplotlib
"""
import argparse
import math
import re
import sys
import threading
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

TRK = re.compile(r"TRK az=([\d.]+) el=([-\d.]+) d=(\d+)(?: age=(\d+))? src=(\w+) st=(\w+)")
HEAD = re.compile(r"head_az=([\d.]+) head_el=([-\d.]+)")   # Phase 3+: where the head really points

state = {"az": 0.0, "el": 0.0, "d": 0.0, "age": 0, "src": "none", "st": "WAIT", "n": 0,
         "head_az": None, "head_el": None}
trail = deque(maxlen=600)
lock = threading.Lock()
eof = threading.Event()


def reader():
    for line in sys.stdin:
        m = TRK.search(line)
        if not m:
            if "TRK wait" not in line:
                sys.stdout.write(line)
                sys.stdout.flush()
            continue
        az, el, d = float(m[1]), float(m[2]), float(m[3])
        with lock:
            state.update(az=az, el=el, d=d, age=int(m[4] or 0), src=m[5], st=m[6])
            h = HEAD.search(line)
            state.update(head_az=float(h[1]) if h else None, head_el=float(h[2]) if h else None)
            state["n"] += 1
            if m[6] == "TRACK":
                ground = d * math.cos(math.radians(el))
                trail.append((math.radians(az), ground))
    eof.set()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--range", type=float, default=0, help="map radius in m (0 = auto)")
    ap.add_argument("--snapshot", help="save one PNG after stdin ends instead of opening a window")
    args = ap.parse_args()

    if args.snapshot:
        import matplotlib
        matplotlib.use("Agg")

    threading.Thread(target=reader, daemon=True).start()

    fig = plt.figure(figsize=(11, 5.5))
    fig.canvas.manager.set_window_title("Antenna tracker") if hasattr(fig.canvas, "manager") and fig.canvas.manager else None
    ax_map = fig.add_subplot(1, 2, 1, projection="polar")
    ax_map.set_theta_zero_location("N")
    ax_map.set_theta_direction(-1)          # clockwise, like a compass
    ax_side = fig.add_subplot(1, 2, 2)
    ax_side.set_aspect("equal")

    trail_ln, = ax_map.plot([], [], color="0.6", lw=1)
    plane_pt, = ax_map.plot([], [], "o", color="tab:blue", ms=9)
    pan_ln, = ax_map.plot([], [], color="tab:red", lw=2.5)
    title = fig.suptitle("waiting for TRK lines...")

    # side view: quarter circle 0-90 deg
    q = [math.radians(a) for a in range(0, 91)]
    ax_side.plot([math.cos(a) for a in q], [math.sin(a) for a in q], color="0.85")
    ax_side.plot([0, 1.1], [0, 0], color="0.5", lw=1)
    for a in (0, 30, 60, 90):
        r = math.radians(a)
        ax_side.text(1.12 * math.cos(r), 1.12 * math.sin(r), f"{a}\N{DEGREE SIGN}", ha="center", va="center", color="0.4")
    tilt_ln, = ax_side.plot([], [], color="tab:red", lw=4)
    side_pt, = ax_side.plot([], [], "o", color="tab:blue", ms=9)
    ax_side.set_xlim(-0.2, 1.3)
    ax_side.set_ylim(-0.3, 1.3)
    ax_side.axis("off")
    ax_side.set_title("tilt (side view)")
    info = ax_side.text(-0.15, -0.25, "", family="monospace", fontsize=10)

    def draw(_frame=None):
        with lock:
            s = dict(state)
            tr = list(trail)
        if s["n"] == 0:
            return
        ground = s["d"] * math.cos(math.radians(s["el"]))
        rmax = args.range or max([g for _, g in tr] + [ground, 100.0]) * 1.15
        ax_map.set_ylim(0, rmax)
        if tr:
            trail_ln.set_data([a for a, _ in tr], [g for _, g in tr])
        th = math.radians(s["az"])
        plane_pt.set_data([th], [ground])
        # Red = the head: measured pan/tilt when the firmware reports it, else the target.
        th_head = math.radians(s["head_az"]) if s["head_az"] is not None else th
        pan_ln.set_data([th_head, th_head], [0, rmax])
        tilt = s["head_el"] if s["head_el"] is not None else min(max(s["el"], 0.0), 90.0)
        tr_ = math.radians(tilt)
        tilt_ln.set_data([0, math.cos(tr_)], [0, math.sin(tr_)])
        er = math.radians(max(min(s["el"], 90.0), -20.0))
        side_pt.set_data([0.9 * math.cos(er)], [0.9 * math.sin(er)])
        color = {"TRACK": "tab:green", "NEAR": "tab:orange", "HOLD": "tab:red"}.get(s["st"], "0.3")
        title.set_text(f"{s['st']}   az {s['az']:.1f}\N{DEGREE SIGN}   el {s['el']:.1f}\N{DEGREE SIGN}   "
                       f"dist {s['d']:.0f} m   fix age {s['age']} ms   src={s['src']}"
                       + (f"\nhead az {s['head_az']:.1f}\N{DEGREE SIGN}   el {s['head_el']:.1f}\N{DEGREE SIGN}"
                          if s["head_az"] is not None else "   (head not homed)"))
        title.set_color(color)
        info.set_text(f"ground range {ground:6.0f} m\nheight above antenna {s['d'] * math.sin(math.radians(s['el'])):5.0f} m")

    if args.snapshot:
        eof.wait()
        draw()
        fig.savefig(args.snapshot, dpi=110)
        return
    _anim = FuncAnimation(fig, draw, interval=100, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()
