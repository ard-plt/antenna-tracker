#!/usr/bin/env python3
"""Send console commands to the tracker over USB serial and print the replies.

Usage: python3 tools/bench_cmd.py [--port /dev/ttyUSB0] "cmd:wait_s" ...
Opening the port resets the ESP32 (DevKit auto-reset), so every run starts UNHOMED:
begin with "zero:1.5" before any goto. TRK lines are hidden.
Example: python3 tools/bench_cmd.py "zero:1.5" "goto 90 45:4" "goto 0 0:4" "status:1"
"""
import argparse
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="/dev/ttyUSB0")
ap.add_argument("steps", nargs="+", help='"command:seconds_to_wait"')
a = ap.parse_args()

s = serial.Serial(a.port, 115200, timeout=0.05)
s.dtr = False
s.rts = True
time.sleep(0.1)
s.rts = False


def pump(sec):
    end = time.time() + sec
    buf = b""
    while time.time() < end:
        buf += s.read(4096)
    for line in buf.decode(errors="replace").splitlines():
        if not line.startswith("TRK"):
            print("  " + line, flush=True)


pump(2.5)
for step in a.steps:
    cmd, wait = step.rsplit(":", 1)
    print(">> " + cmd, flush=True)
    s.write((cmd + "\n").encode())
    pump(float(wait))
