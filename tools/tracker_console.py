#!/usr/bin/env python3
"""Console + MAVLink feed for the tracker over its one USB port (Linux).

Problem: if mavlink-router opens the ESP32's USB serial port itself, nothing
else can open it, so you cannot see the TRK/ST lines or type commands.
This tool owns the serial port instead:

  mavlink-router --UDP--> tracker_console.py --serial--> ESP32
                                   ^  |
                 your typed lines -+  +-> tracker text printed here

It only forwards router -> tracker. Nothing is ever sent back toward the
router, so no MAVLink can reach the aircraft from the tracker side.

Usage:
  python3 tools/tracker_console.py --serial /dev/ttyUSB0 --udp-port 14570
mavlink-router needs a matching endpoint (see tools/mavlink-router.tracker-udp.conf).
Needs: pip install pyserial
"""
import argparse
import os
import select
import socket
import sys

import serial  # pyserial


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serial", required=True, help="ESP32 port, e.g. /dev/ttyUSB0 or /dev/serial/by-id/...")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--udp-port", type=int, default=14570, help="UDP port mavlink-router sends to")
    ap.add_argument("--quiet-trk", action="store_true", help="hide TRK lines, show only ST/OK/ERR")
    args = ap.parse_args()

    ser = serial.Serial(args.serial, args.baud, timeout=0)
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(("127.0.0.1", args.udp_port))
    udp.setblocking(False)
    print(f"tracker_console: {args.serial} @ {args.baud}, MAVLink in on udp/{args.udp_port}. "
          "Type commands (help, status, trackerpos ...). Ctrl-C to quit.", file=sys.stderr)

    rx = b""
    fwd_bytes = 0
    while True:
        r, _, _ = select.select([udp, ser.fileno(), sys.stdin], [], [], 1.0)
        if udp in r:
            while True:
                try:
                    data = udp.recv(4096)
                except BlockingIOError:
                    break
                ser.write(data)
                fwd_bytes += len(data)
        if ser.fileno() in r:
            rx += ser.read(4096)
            while b"\n" in rx:
                line, rx = rx.split(b"\n", 1)
                text = bytes(c for c in line if 32 <= c < 127).decode()
                if text and not (args.quiet_trk and text.startswith("TRK")):
                    print(text, flush=True)
            if len(rx) > 4096:  # no newline for a long time: junk
                rx = b""
        if sys.stdin in r:
            line = sys.stdin.readline()
            if not line:
                break
            # Whole line in one write so it cannot be split by a MAVLink frame.
            ser.write(line.strip().encode("ascii", "ignore") + b"\n")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
