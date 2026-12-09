#!/usr/bin/env python3
"""TRK lines (stdin) -> Gazebo antenna_tracker pan/tilt joint commands.

  udp listener | .pio/build/native/program feed 100 | python3 tools/gz_tracker_bridge.py

Reads the tracker's own az/el output (the TRK lines of `program feed`, or of
the real board) and moves the antenna_tracker model in sim/gazebo/ to match.
It only publishes Gazebo topics; it never sends MAVLink.

Angle convention (checked by flying the Zephyr north, east and overhead and
watching the boresight hit it):
  * The world is ENU: Gazebo +X = east, +Y = north, +Z = up.
  * The tracker model is placed with yaw +90 deg, so its pan zero (+X, red nose)
    faces north. A compass pan angle (clockwise from north) therefore becomes
        pan_joint_rad = -radians(pan_deg)
    because Gazebo joint angles are counter-clockwise seen from above.
  * tilt_joint_rad = radians(el_deg), clamped to 0..90 deg.

When the TRK line carries `pan=.. head_az=.. head_el=..` (Phase 3 firmware, homed),
the model simply follows the firmware's own pan/tilt angles. Otherwise (older
firmware) it computes them itself:
Pan uses the firmware's cable-wrap rule (lib/tracker_math cablewrap.cpp,
choose_pan): continuous angle, shortest way round, unwind only past +-270 deg.
Both axes are rate-limited to the firmware's planned motor speeds so the model
moves like the real steppers would. In NEAR / HOLD / wait the last command is
kept. Other lines are passed through to stdout.
"""
import argparse
import math
import re
import sys
import threading
import time

from gz.msgs10.double_pb2 import Double
from gz.transport13 import Node

TRK = re.compile(r"TRK az=([\d.]+) el=([-\d.]+) d=(\d+)(?: age=(\d+))? src=(\w+) st=(\w+)")
HEAD = re.compile(r"pan=([-\d.]+) head_az=([\d.]+) head_el=([-\d.]+)")

# Same values as include/config.h
PAN_LIMIT_DEG = 270.0
PAN_UNWIND_MARGIN_DEG = 3.0
TILT_MIN_DEG, TILT_MAX_DEG = 0.0, 90.0
PAN_MAX_SPEED_DEG_S = 90.0
TILT_MAX_SPEED_DEG_S = 45.0


def wrap_180(a):
    a = math.fmod(a + 180.0, 360.0)
    if a < 0:
        a += 360.0
    return a - 180.0


def choose_pan(az_deg, current_pan_deg, limit=PAN_LIMIT_DEG, margin=PAN_UNWIND_MARGIN_DEG):
    """Python copy of trk::choose_pan with north_deg = 0."""
    base = az_deg % 360.0
    shortest = current_pan_deg + wrap_180(base - current_pan_deg)
    if -limit <= shortest <= limit:
        return shortest
    if shortest > limit and shortest - limit <= margin:
        return limit
    if shortest < -limit and -limit - shortest <= margin:
        return -limit
    return shortest - 360.0 if shortest > limit else shortest + 360.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default="antenna_tracker", help="topic prefix /<model>/pan_cmd")
    ap.add_argument("--rate", type=float, default=20.0, help="publish rate, Hz")
    ap.add_argument("--quiet", action="store_true", help="do not echo TRK lines")
    args = ap.parse_args()

    node = Node()
    pub_pan = node.advertise(f"/{args.model}/pan_cmd", Double)
    pub_tilt = node.advertise(f"/{args.model}/tilt_cmd", Double)

    lock = threading.Lock()
    goal = {"pan": 0.0, "tilt": 0.0}      # degrees, compass pan / elevation
    done = threading.Event()

    def reader():
        for line in sys.stdin:
            m = TRK.search(line)
            if m:
                if not args.quiet:
                    sys.stdout.write(line)
                h = HEAD.search(line)
                if h:
                    # Phase 3 firmware drives the axes itself: show its real pan/tilt.
                    with lock:
                        goal["pan"] = float(h[1])
                        goal["tilt"] = min(max(float(h[3]), TILT_MIN_DEG), TILT_MAX_DEG)
                elif m[6] == "TRACK":
                    az, el = float(m[1]), float(m[2])
                    with lock:
                        goal["pan"] = choose_pan(az, goal["pan"])
                        goal["tilt"] = min(max(el, TILT_MIN_DEG), TILT_MAX_DEG)
            else:
                sys.stdout.write(line)
            sys.stdout.flush()
        done.set()

    threading.Thread(target=reader, daemon=True).start()

    cmd = {"pan": 0.0, "tilt": 0.0}
    dt = 1.0 / args.rate
    last = time.monotonic()
    msg = Double()
    while not done.is_set():
        time.sleep(dt)
        now = time.monotonic()
        step = now - last
        last = now
        with lock:
            g = dict(goal)
        for axis, vmax in (("pan", PAN_MAX_SPEED_DEG_S), ("tilt", TILT_MAX_SPEED_DEG_S)):
            err = g[axis] - cmd[axis]
            cmd[axis] += max(-vmax * step, min(vmax * step, err))
        msg.data = -math.radians(cmd["pan"])
        pub_pan.publish(msg)
        msg.data = math.radians(cmd["tilt"])
        pub_tilt.publish(msg)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
