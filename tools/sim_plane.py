#!/usr/bin/env python3
"""Fake ArduPlane that streams MAVLink to the antenna tracker (Phase 2 bench tool).

Sends what the tracker listens to: HEARTBEAT (1 Hz), GLOBAL_POSITION_INT
(--rate Hz) and HOME_POSITION (every 5 s, unless --no-home), plus a SiK-style
RADIO_STATUS (1 Hz, weaker with range) for tools/field_log.py. Also sends a
QGC-style GCS heartbeat (sysid 255) so the tracker's vehicle filter is exercised.
The plane sits disarmed at home for --parked seconds, then arms and flies.

Truth (what the tracker should show, ignoring lead) goes to stderr once a second.

Outputs (--out):
  -                       raw bytes to stdout, e.g. pipe into the host harness:
                          sim_plane.py --out - | .pio/build/native/program feed
  udpout:127.0.0.1:14570  UDP, e.g. into tracker_console.py
  /dev/ttyUSB0            straight to the ESP32 (USB serial, --baud); tracker
                          text lines are printed to stdout

Console commands can ride along in the same stream, like typing them:
  --cmd home --cmd track@25      'home' at t=0, 'track' at t=25 s

Scenarios: circle, overhead, flyaway, dropout.  Needs: pip install pymavlink pyserial
"""
import argparse
import math
import sys
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

TRACKER_HEIGHT_M = 1.5          # must match TRACKER_HEIGHT_M in include/config.h
M_PER_DEG_LAT = 111_132.0       # flat-earth is fine for a simulator


class StdoutWriter:
    def write(self, data):
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()


def enu_to_latlon(home_lat, home_lon, e, n):
    lat = home_lat + n / M_PER_DEG_LAT
    lon = home_lon + e / (M_PER_DEG_LAT * math.cos(math.radians(home_lat)))
    return lat, lon


def scenario_state(name, t):
    """Return (e, n, u_rel, ve, vn, vu, sending) for flight time t >= 0 (seconds)."""
    speed = 22.0
    if name in ("circle", "dropout"):
        r, cn, alt = 400.0, 600.0, 120.0
        w = speed / r
        a = w * t
        e, n = r * math.sin(a), cn - r * math.cos(a)
        ve, vn = speed * math.cos(a), speed * math.sin(a)
        sending = True
        if name == "dropout":
            # 2 s gaps every 15 s (dead-reckon), one 8 s gap at t=40..48 (-> HOLD)
            sending = not ((t % 15.0) > 13.0 or 40.0 <= t < 48.0)
        return e, n, alt, ve, vn, 0.0, sending
    if name == "overhead":
        # East-west passes straight over the tracker at 80 m, back and forth.
        leg = 3000.0
        d = (speed * t) % (2 * leg)
        if d < leg:
            return 1500.0 - d, 0.0, 80.0, -speed, 0.0, 0.0, True
        return -1500.0 + (d - leg), 0.0, 80.0, speed, 0.0, 0.0, True
    if name == "flyaway":
        hdg = math.radians(45.0)
        dist = min(speed * t, 15_000.0)
        moving = speed * t < 15_000.0
        climb = 2.0 if moving else 0.0
        u = min(30.0 + 2.0 * t, 300.0)
        v = speed if moving else 0.0
        return (dist * math.sin(hdg), dist * math.cos(hdg), u,
                v * math.sin(hdg), v * math.cos(hdg), climb if u < 300.0 else 0.0, True)
    raise ValueError(name)


def truth(e, n, u_rel):
    h = math.hypot(e, n)
    az = math.degrees(math.atan2(e, n)) % 360.0
    el = math.degrees(math.atan2(u_rel - TRACKER_HEIGHT_M, h))
    return az, el, math.hypot(h, u_rel - TRACKER_HEIGHT_M)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="circle", choices=["circle", "overhead", "flyaway", "dropout"])
    ap.add_argument("--out", default="-", help="'-', udpout:HOST:PORT or a serial device")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--home", default="40.0,30.0,100.0", help="lat,lon,alt_amsl of take-off point")
    ap.add_argument("--rate", type=float, default=5.0, help="GLOBAL_POSITION_INT rate, Hz")
    ap.add_argument("--parked", type=float, default=5.0, help="seconds disarmed at home first")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after N s (0 = run forever)")
    ap.add_argument("--no-home", action="store_true", help="never send HOME_POSITION")
    ap.add_argument("--sysid", type=int, default=1)
    ap.add_argument("--cmd", action="append", default=[], metavar="TEXT[@SEC]",
                    help="send a console command line at SEC seconds (default 0); repeatable")
    args = ap.parse_args()

    cmds = []
    for c in args.cmd:
        text, _, at = c.rpartition("@") if "@" in c else (c, "", "0")
        cmds.append((float(at), text))
    cmds.sort()

    home_lat, home_lon, home_alt = (float(x) for x in args.home.split(","))
    serial_port = None
    if args.out == "-":
        out = StdoutWriter()
    elif args.out.startswith("udpout:"):
        out = mavutil.mavlink_connection(args.out)
    else:
        import serial  # pyserial
        serial_port = serial.Serial(args.out, args.baud, timeout=0)
        out = serial_port

    plane = mavlink2.MAVLink(out, srcSystem=args.sysid, srcComponent=1)
    gcs = mavlink2.MAVLink(out, srcSystem=255, srcComponent=190)
    radio = mavlink2.MAVLink(out, srcSystem=51, srcComponent=68)  # SiK radio

    t0 = time.monotonic()
    next_pos = next_hb = next_home = next_truth = next_radio = 0.0
    rx = b""
    while True:
        now = time.monotonic() - t0
        if args.duration and now > args.duration:
            break
        flying = now >= args.parked
        tf = now - args.parked
        if flying:
            e, n, u, ve, vn, vu, sending = scenario_state(args.scenario, tf)
        else:
            e = n = u = ve = vn = vu = 0.0
            sending = True

        while cmds and now >= cmds[0][0]:
            out.write((cmds.pop(0)[1] + "\n").encode())

        if now >= next_hb:
            next_hb += 1.0
            base = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if flying:
                base |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
            plane.heartbeat_send(mavlink2.MAV_TYPE_FIXED_WING, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                 base, 10, mavlink2.MAV_STATE_ACTIVE)
            gcs.heartbeat_send(mavlink2.MAV_TYPE_GCS, mavlink2.MAV_AUTOPILOT_INVALID, 0, 0, 0)

        if not args.no_home and now >= next_home:
            next_home += 5.0
            plane.home_position_send(int(home_lat * 1e7), int(home_lon * 1e7), int(home_alt * 1000),
                                     0, 0, 0, [1, 0, 0, 0], 0, 0, 0)

        if now >= next_pos:
            next_pos += 1.0 / args.rate
            if sending:
                lat, lon = enu_to_latlon(home_lat, home_lon, e, n)
                hdg = int((math.degrees(math.atan2(ve, vn)) % 360.0) * 100) if (ve or vn) else 65535
                plane.global_position_int_send(
                    int(now * 1000) & 0xFFFFFFFF, int(lat * 1e7), int(lon * 1e7),
                    int((home_alt + u) * 1000), int(u * 1000),
                    int(vn * 100), int(ve * 100), int(-vu * 100), hdg)

        if flying and now >= next_radio:
            # SiK-style RADIO_STATUS from the ground radio (sysid 51), weaker with range.
            next_radio += 1.0
            rng = max(math.hypot(e, n, u), 1.0)
            dbm = -40.0 - 20.0 * math.log10(rng / 10.0)
            raw = max(0, min(254, int((dbm + 127.0) * 1.9)))
            radio.radio_status_send(raw, max(0, raw - 6), 100, 40, 38, 0, 0)

        if now >= next_truth:
            next_truth += 1.0
            az, el, d = truth(e, n, u)
            print(f"SIM t={now:5.1f} {'ARMED' if flying else 'parked'} truth az={az:.1f} el={el:.1f} "
                  f"d={d:.0f}{'' if sending else ' (dropout)'}", file=sys.stderr, flush=True)

        if serial_port is not None:
            rx += serial_port.read(512)
            while b"\n" in rx:
                line, rx = rx.split(b"\n", 1)
                text = bytes(c for c in line if 32 <= c < 127).decode()
                if text:
                    print(text, flush=True)
        time.sleep(0.01)


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, BrokenPipeError):
        pass
