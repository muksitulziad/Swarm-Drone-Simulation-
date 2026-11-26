#!/usr/bin/env bash
# Each child gets its own session; cleanup targets only sessions started here.
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search}
RUN=${SWARM_RUN_DIR:-$ROOT/run}
HEADLESS=0
[[ ${1:-} != --headless ]] || { HEADLESS=1; shift; }
[[ $# == 0 ]] || { printf 'Usage: bash scripts/run_sim.sh [--headless]\n' >&2; exit 2; }
[[ $(uname -s) == Linux ]] || { printf 'Run on Ubuntu Linux, not native Windows.\n' >&2; exit 1; }
[[ -f /opt/ros/humble/setup.bash ]] || { printf 'ROS 2 Humble missing.\n' >&2; exit 1; }
# ROS setup files are not nounset-safe.
set +u
source /opt/ros/humble/setup.bash
[[ ! -f $PREFIX/venv/bin/activate ]] || source "$PREFIX/venv/bin/activate"
set -u
for tool in gz ros2 setsid flock mavproxy.py python3; do command -v "$tool" >/dev/null || { printf 'Missing %s\n' "$tool" >&2; exit 1; }; done
AP=$PREFIX/sources/ardupilot
BIN=$AP/build/sitl/bin/arducopter
[[ -x $BIN && -f $PREFIX/plugin-build/libArduPilotPlugin.so ]] || { printf 'Run setup_jetson.sh first.\n' >&2; exit 1; }
# Avoid cross-talk with unrelated local Gazebo simulations.
export GZ_PARTITION=${GZ_PARTITION:-two_drone_search_${USER}_$$}
export GZ_VERSION=harmonic
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PREFIX/plugin-build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
mkdir -p "$RUN"
RUN=$(cd "$RUN" && pwd)
export GZ_SIM_RESOURCE_PATH="$RUN/models:${GZ_SIM_RESOURCE_PATH:-}"
# Lock before generating resources, so another launch cannot rewrite live models.
exec 9>"$RUN/launcher.lock"
flock -n 9 || { printf 'Another launcher owns %s\n' "$RUN" >&2; exit 1; }
python3 "$ROOT/sim/generate_world.py" --upstream "$PREFIX/sources/ardupilot_gazebo" --output "$RUN"
mkdir -p "$RUN/logs" "$RUN/sitl_1" "$RUN/sitl_2"
pids=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  # Give all groups a bounded graceful shutdown, then reap every leader.
  sleep 2
  for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start() {
  local name=$1 directory=$2
  shift 2
  (cd "$directory" && exec setsid "$@") >"$RUN/logs/$name.log" 2>&1 < /dev/null &
  pids+=("$!")
  printf '%s pid=%s log=%s\n' "$name" "$!" "$RUN/logs/$name.log"
}
gzargs=(sim -r -v 3 "$RUN/search.sdf")
if [[ $HEADLESS == 1 ]]; then gzargs=(sim -s -r --headless-rendering -v 3 "$RUN/search.sdf"); fi
start gazebo "$ROOT" gz "${gzargs[@]}"
for i in 0 1; do
  n=$((i+1)); port=$((5760+10*i)); fdm=$((9002+10*i)); udp=$((14550+10*i))
  start "sitl_$n" "$RUN/sitl_$n" "$BIN" -S --model JSON -I"$i" --sysid "$n" --speedup 1 --sim-address=127.0.0.1 --sim-port-out "$fdm" --serial0 "tcp:$port" --home=-35.363262,149.165237,584,0 --defaults "$AP/Tools/autotest/default_params/copter.parm,$AP/Tools/autotest/default_params/gazebo-iris.parm"
  # TCP connection test has a wall-time deadline (SITL may await Gazebo).
  python3 - "$port" <<'PY'
import socket, sys, time
end = time.monotonic() + 45
while time.monotonic() < end:
    try:
        with socket.create_connection(('127.0.0.1', int(sys.argv[1])), timeout=1):
            break
    except OSError:
        time.sleep(0.5)
else:
    raise SystemExit('SITL TCP startup timeout; inspect run/logs')
PY
  start "mavproxy_$n" "$RUN/sitl_$n" mavproxy.py --master "tcp:127.0.0.1:$port" --out "udp:127.0.0.1:$udp" --non-interactive --default-modules=link --streamrate=10
  # '[' means Gazebo -> ROS only. Explicit rclcpp overrides implement SensorDataQoS.
  start "image_bridge_$n" "$ROOT" ros2 run ros_gz_bridge parameter_bridge "/drone_$n/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image" --ros-args -r "__node:=drone_${n}_image_bridge" \
    -p "qos_overrides./drone_$n/camera/image_raw.publisher.reliability:=best_effort" \
    -p "qos_overrides./drone_$n/camera/image_raw.publisher.durability:=volatile" \
    -p "qos_overrides./drone_$n/camera/image_raw.publisher.history:=keep_last" \
    -p "qos_overrides./drone_$n/camera/image_raw.publisher.depth:=5"
 done
start clock_bridge "$ROOT" ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' --ros-args -r __node:=swarm_clock_bridge
printf 'Simulation processes started (not proof of healthy flight). Ctrl-C to stop. Logs: %s/logs\n' "$RUN"
while :; do
  for pid in "${pids[@]}"; do
    if ! kill -0 "$pid" 2>/dev/null; then
      printf 'Child %s exited; stopping owned process groups. Check logs.\n' "$pid" >&2
      exit 1
    fi
  done
  sleep 1
done
