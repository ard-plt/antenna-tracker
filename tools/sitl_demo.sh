#!/usr/bin/env bash
# Visual SITL demo: ArduPlane SITL -> mavlink-router -> tracker code (host build) -> tracker_view.py
# Fly the plane from QGroundControl (it connects on UDP 14550 by itself).
# Nothing here talks to real hardware. Ctrl-C stops everything.
#
# Env overrides: ARDUPILOT=~/ardupilot  ROUTERD=~/src/mavlink-router/build/src/mavlink-routerd
#                PY=python3  HOME_LOC=40.0,30.0,100,0
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
ARDUPILOT="${ARDUPILOT:-$HOME/ardupilot}"
ROUTERD="${ROUTERD:-$HOME/src/mavlink-router/build/src/mavlink-routerd}"
PY="${PY:-python3}"
HOME_LOC="${HOME_LOC:-40.0,30.0,100,0}"
PROG="$HERE/.pio/build/native/program"

[ -x "$ARDUPILOT/build/sitl/bin/arduplane" ] || { echo "build ArduPlane SITL first: cd $ARDUPILOT && ./waf plane"; exit 1; }
[ -x "$ROUTERD" ] || { echo "mavlink-routerd not found at $ROUTERD"; exit 1; }
[ -x "$PROG" ] || { echo "run 'pio run -e native' in $HERE first"; exit 1; }

TMP="$(mktemp -d)"
cleanup() { kill $(jobs -p) 2>/dev/null || true; wait 2>/dev/null || true; rm -rf "$TMP"; }
trap cleanup EXIT INT TERM

cat > "$TMP/router.conf" <<CONF
[General]
TcpServerPort = 0
ReportStats = false
[TcpEndpoint sitl]
Address = 127.0.0.1
Port = 5760
[UdpEndpoint tracker]
Mode = Normal
Address = 127.0.0.1
Port = 14570
[UdpEndpoint qgc]
Mode = Normal
Address = 127.0.0.1
Port = 14550
CONF

(cd "$TMP" && "$ARDUPILOT/build/sitl/bin/arduplane" --model plane --home "$HOME_LOC" -I0 > sitl.log 2>&1) &
sleep 3
"$ROUTERD" -c "$TMP/router.conf" > "$TMP/router.log" 2>&1 &
echo "SITL + mavlink-router running. Open QGroundControl to fly (Takeoff, then click the map to go somewhere)."

# UDP 14570 -> host tracker code -> live view. The listener never sends anything back.
"$PY" -c '
import socket, sys
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("127.0.0.1", 14570))
out = sys.stdout.buffer
while True:
    out.write(s.recv(4096)); out.flush()
' | "$PROG" feed 200 | "$PY" "$HERE/tools/tracker_view.py"
