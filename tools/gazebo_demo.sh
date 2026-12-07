#!/usr/bin/env bash
# 3D SITL demo: Gazebo (Zephyr on the runway + antenna tracker model)
#   ArduPlane SITL <-JSON-> Gazebo
#   ArduPlane SITL -> mavlink-router -> UDP 14550 (QGroundControl)
#                                    -> UDP 14570 -> tracker code (program feed) -> gz_tracker_bridge.py -> Gazebo
# Fly the plane from QGroundControl (it connects on UDP 14550 by itself).
# Nothing here talks to real hardware, and only SITL and QGC send MAVLink.
# Ctrl-C or closing the Gazebo window stops everything.
#
# Env overrides: ARDUPILOT=~/ardupilot  ARDUPILOT_GAZEBO=~/ardupilot_gazebo
#                ROUTERD=~/src/mavlink-router/build/src/mavlink-routerd  PY=python3
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
ARDUPILOT="${ARDUPILOT:-$HOME/ardupilot}"
ARDUPILOT_GAZEBO="${ARDUPILOT_GAZEBO:-$HOME/ardupilot_gazebo}"
ROUTERD="${ROUTERD:-$HOME/src/mavlink-router/build/src/mavlink-routerd}"
PY="${PY:-python3}"
PROG="$HERE/.pio/build/native/program"
WORLD="$HERE/sim/gazebo/worlds/tracker_runway.sdf"

# World origin (spherical_coordinates in the world file) = SITL home = Zephyr start.
ORIGIN_LAT=-35.363262 ORIGIN_LON=149.165237 ORIGIN_ALT=584
# Tracker model pose in the world (ENU metres) and its tilt-axis height.
TRK_E=-8 TRK_N=0 TRK_H=1.36

[ -x "$ARDUPILOT/build/sitl/bin/arduplane" ] || { echo "build ArduPlane SITL first: cd $ARDUPILOT && ./waf plane"; exit 1; }
[ -f "$ARDUPILOT_GAZEBO/build/libArduPilotPlugin.so" ] || { echo "build ardupilot_gazebo first ($ARDUPILOT_GAZEBO/build)"; exit 1; }
[ -x "$ROUTERD" ] || { echo "mavlink-routerd not found at $ROUTERD"; exit 1; }
[ -x "$PROG" ] || { echo "run 'pio run -e native' in $HERE first"; exit 1; }
command -v gz >/dev/null || { echo "gz (Gazebo Harmonic) not found"; exit 1; }

# Gazebo discovery over multicast does not work on this laptop's Wi-Fi interface;
# keep all Gazebo transport on loopback (server, GUI, bridge and gz CLI all inherit this).
export GZ_IP=127.0.0.1
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GAZEBO/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$HERE/sim/gazebo/models:$HERE/sim/gazebo/worlds:$ARDUPILOT_GAZEBO/models:$ARDUPILOT_GAZEBO/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

TMP="$(mktemp -d)"
cleanup() {
  trap - EXIT INT TERM
  if [ -n "${GZ_PGID:-}" ]; then
    kill -- "-$GZ_PGID" 2>/dev/null || true
    sleep 1
    kill -9 -- "-$GZ_PGID" 2>/dev/null || true
  fi
  # SITL catches SIGTERM but never acts on it once Gazebo is gone (lock-step wait).
  [ -n "${SITL_PID:-}" ] && kill -9 "$SITL_PID" 2>/dev/null || true
  rm -rf "$TMP"
  # Everything else (SITL, router, listener, program, bridge) is in this script's
  # process group (run it from a terminal or with setsid): stop the whole group.
  kill -- 0 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# 1. Gazebo (server + GUI) in its own process group so it can be stopped as a whole.
setsid gz sim -r "$WORLD" > "$TMP/gz.log" 2>&1 &
GZ_PID=$!
GZ_PGID=$GZ_PID
echo "starting Gazebo..."
for _ in $(seq 60); do
  gz topic -l 2>/dev/null | grep -q "/world/tracker_runway/clock" && break
  sleep 1
done

# 2. ArduPlane SITL talking JSON to the ArduPilotPlugin in the Zephyr model.
(cd "$TMP" && exec "$ARDUPILOT/build/sitl/bin/arduplane" --model JSON -I0 \
    --home "$ORIGIN_LAT,$ORIGIN_LON,$ORIGIN_ALT,0" \
    --defaults "$ARDUPILOT/Tools/autotest/models/plane.parm,$ARDUPILOT/Tools/autotest/default_params/gazebo-zephyr.parm" \
    > sitl.log 2>&1) &
SITL_PID=$!
sleep 3

# 3. mavlink-router: SITL TCP 5760 -> tracker (UDP 14570) + QGC (UDP 14550).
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
"$ROUTERD" -c "$TMP/router.conf" > "$TMP/router.log" 2>&1 &

# 4. Camera: just behind the tracker (south-west of it), looking north over it and the runway.
for _ in $(seq 30); do
  gz service -l 2>/dev/null | grep -q "^/gui/move_to/pose$" && break
  sleep 1
done
"$PY" - <<'PYCAM' >/dev/null 2>&1 || true
import math, subprocess
cam, tgt = (-14.0, -7.0, 3.0), (-6.0, 4.0, 2.4)
dx, dy, dz = (t - c for t, c in zip(tgt, cam))
yaw = math.atan2(dy, dx); pitch = -math.atan2(dz, math.hypot(dx, dy))   # Gazebo: +pitch = look down
cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
q = (cy * cp, -sy * sp, cy * sp, sy * cp)  # w, x, y, z (roll 0)
req = (f"pose: {{position: {{x: {cam[0]}, y: {cam[1]}, z: {cam[2]}}}, "
       f"orientation: {{w: {q[0]}, x: {q[1]}, y: {q[2]}, z: {q[3]}}}}}")
subprocess.run(["gz", "service", "-s", "/gui/move_to/pose", "--reqtype", "gz.msgs.GUICamera",
                "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req])
PYCAM

echo "Gazebo + SITL + mavlink-router running. Open QGroundControl to fly (Takeoff, then click the map)."

# 5. UDP 14570 -> host tracker code -> Gazebo. The listener never sends anything back.
#    First it tells the tracker where it stands (trackerpos console line), because
#    the model is 8 m from the plane's home point, then it relays the MAVLink bytes.
(
  "$PY" - "$ORIGIN_LAT" "$ORIGIN_LON" "$ORIGIN_ALT" "$TRK_E" "$TRK_N" "$TRK_H" <<'PYLISTEN'
import math, socket, sys
lat0, lon0, alt0, e, n, h = map(float, sys.argv[1:])
lat = lat0 + n / 111132.954
lon = lon0 + e / (111319.488 * math.cos(math.radians(lat0)))
out = sys.stdout.buffer
out.write(f"trackerpos {lat:.7f} {lon:.7f} {alt0 + h:.2f}\n".encode()); out.flush()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("127.0.0.1", 14570))
while True:
    out.write(s.recv(4096)); out.flush()
PYLISTEN
) | "$PROG" feed 100 | "$PY" "$HERE/tools/gz_tracker_bridge.py" &

wait "$GZ_PID" || true
echo "Gazebo closed, stopping."
