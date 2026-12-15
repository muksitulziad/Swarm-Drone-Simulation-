#!/usr/bin/env bash
# Each child gets its own session; cleanup targets only sessions started here.
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search}
RUN=${SWARM_RUN_DIR:-$ROOT/run}
HEADLESS=0
threads=${SWARM_INFERENCE_THREADS:-2}
[[ $threads =~ ^[1-4]$ ]] || { echo "Set SWARM_INFERENCE_THREADS to 1..4." >&2; exit 2; }
full_mission=0
if [[ ${1:-} == --laptop ]]; then
  full_mission=1
  HEADLESS=1
  export __NV_PRIME_RENDER_OFFLOAD=${__NV_PRIME_RENDER_OFFLOAD:-1} __GLX_VENDOR_LIBRARY_NAME=${__GLX_VENDOR_LIBRARY_NAME:-nvidia}
  shift
fi
[[ ${1:-} != --headless ]] || { HEADLESS=1; shift; }
mission_args=()
config_path=""
if (( full_mission )) && [[ ${1:-} == --config && $# == 2 ]]; then
  config_path=$(realpath -e -- "$2")
  mission_args=(--config "$config_path")
  shift 2
fi
[[ $# == 0 ]] || { printf 'Usage: bash scripts/run_sim.sh [--headless | --laptop [--config FILE]]\n' >&2; exit 2; }
[[ $(uname -s) == Linux ]] || { printf 'Run on Ubuntu Linux, not native Windows.\n' >&2; exit 1; }
source "$ROOT/scripts/platform.sh"
[[ -f /opt/ros/$distro/setup.bash ]] || { echo "ROS 2 $distro missing." >&2; exit 1; }
# ROS setup files are not nounset-safe.
set +u
source "/opt/ros/$distro/setup.bash"
[[ ! -f $PREFIX/bridge/install/local_setup.bash ]] || source "$PREFIX/bridge/install/local_setup.bash"
[[ ! -f $PREFIX/venv/bin/activate ]] || source "$PREFIX/venv/bin/activate"
set -u
for tool in gz ros2 setsid flock mavproxy.py python3; do command -v "$tool" >/dev/null || { printf 'Missing %s\n' "$tool" >&2; exit 1; }; done
AP=$PREFIX/sources/ardupilot
BIN=$AP/build/sitl/bin/arducopter
[[ -x $BIN && -f $PREFIX/plugin-build/libArduPilotPlugin.so ]] || { printf 'Run setup_ubuntu.sh first.\n' >&2; exit 1; }
# All runs use the same simulator ports, even with separate output directories.
exec 7>>"$PREFIX/simulator.lock"
flock -n 7 || { echo 'Another simulator owns the prefix.' >&2; exit 1; }
if (( full_mission )); then
  landing_budget=$(python - "$config_path" <<'PY'
import math, sys
from swarm_search.cli import load_config
mission, _, runtime = load_config(sys.argv[1] or None)
if (runtime.endpoint_1, runtime.endpoint_2) != ("udpin:127.0.0.1:14550", "udpin:127.0.0.1:14560"):
    raise SystemExit("Laptop launcher requires the two simulator loopback endpoints")
print(math.ceil(mission.land_timeout) + 5)
PY
  )
fi
python3 - <<'PY'
import socket
for kind, ports in ((socket.SOCK_STREAM, (5760, 5770)), (socket.SOCK_DGRAM, (9002, 9012, 14550, 14560))):
    for port in ports:
        with socket.socket(socket.AF_INET, kind) as probe:
            if kind == socket.SOCK_STREAM:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind(("127.0.0.1", port))
            except OSError as exc:
                raise SystemExit(f"Simulator loopback port {port} unavailable: {exc}")
PY
# Avoid cross-talk with unrelated local Gazebo simulations.
export GZ_PARTITION=${GZ_PARTITION:-two_drone_search_${USER}_$$}
export GZ_VERSION=$gazebo
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PREFIX/plugin-build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
if [[ $distro == jazzy ]]; then
  check_jazzy_sources || exit 1
  ros2 pkg prefix ros_gz_bridge >/dev/null || exit 1
fi
mkdir -p "$RUN"
RUN=$(cd "$RUN" && pwd)
export GZ_SIM_RESOURCE_PATH="$RUN/models:${GZ_SIM_RESOURCE_PATH:-}"
# Lock before generating resources, so another launch cannot rewrite live models.
exec 9>"$RUN/launcher.lock"
flock -n 9 || { printf 'Another launcher owns %s\n' "$RUN" >&2; exit 1; }
if [[ ! -d $HOME/.cache/two_drone_search/sources/gazebo_models && ${SWARM_ALLOW_DOWNLOADS:-0} != 1 ]]; then
  echo 'World assets missing. Run approved provisioning first.' >&2
  exit 1
fi
python3 "$ROOT/sim/generate_world.py" --upstream "$PREFIX/sources/ardupilot_gazebo" --output "$RUN" --camera-rate 10
mkdir -p "$RUN/logs" "$RUN/sitl_1" "$RUN/sitl_2"
pids=()
mission_pid=
cleanup() {
  trap - EXIT
  trap '' INT TERM
  if [[ -n $mission_pid ]]; then
    kill -TERM "$mission_pid" 2>/dev/null || true
    deadline=$((SECONDS + landing_budget))
    while kill -0 "$mission_pid" 2>/dev/null && (( SECONDS < deadline )); do sleep 0.25; done
    if kill -0 "$mission_pid" 2>/dev/null; then
      echo "Coordinator exceeded landing deadline; landing unconfirmed" >&2
      kill -KILL -- "-$mission_pid" 2>/dev/null || true
    fi
    wait "$mission_pid" 2>/dev/null || true
  fi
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
bridge_topics=('/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock')
bridge_qos=(--ros-args -r __node:=swarm_bridge)
for i in 0 1; do
  n=$((i+1)); port=$((5760+10*i)); fdm=$((9002+10*i))
  start "sitl_$n" "$RUN/sitl_$n" "$BIN" -S --model JSON -I"$i" --sysid "$n" --speedup 1 --sim-address=127.0.0.1 --sim-port-out "$fdm" --serial0 "tcp:$port" --home=-35.363262,149.165237,584,0 --defaults "$AP/Tools/autotest/default_params/copter.parm,$AP/Tools/autotest/default_params/gazebo-iris.parm"
done
for i in 0 1; do
  n=$((i+1)); port=$((5760+10*i)); udp=$((14550+10*i))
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
  topic="/drone_$n/camera/image_raw"
  bridge_topics+=("$topic@sensor_msgs/msg/Image[gz.msgs.Image")
  bridge_qos+=(-p "qos_overrides.$topic.publisher.reliability:=best_effort"
               -p "qos_overrides.$topic.publisher.depth:=1")
done
bridge_prefix=$(ros2 pkg prefix ros_gz_bridge)
start bridge "$ROOT" "$bridge_prefix/lib/ros_gz_bridge/parameter_bridge" "${bridge_topics[@]}" "${bridge_qos[@]}"
if (( full_mission )); then
  start vision "$ROOT" python -m swarm_vision --backend tflite --model "$PREFIX/models/efficientdet_lite0.tflite" \
    --threads "$threads" --rate-hz "${SWARM_INFERENCE_HZ:-5}"
  # Check actual deliveries before the coordinator starts its flight watchdogs.
  for topic in /clock /drone_{1,2}/camera/image_raw; do
    field=width
    msg_type=sensor_msgs/msg/Image
    if [[ $topic == /clock ]]; then field=clock; msg_type=rosgraph_msgs/msg/Clock; fi
    timeout 120 ros2 topic echo "$topic" "$msg_type" --no-daemon --once --field "$field" \
      --qos-reliability best_effort >/dev/null || { echo "Timed out waiting for $topic; see $RUN/logs" >&2; exit 1; }
  done
  for pid in "${pids[@]}"; do
    kill -0 "$pid" || { echo "A simulator component exited during startup; see $RUN/logs" >&2; exit 1; }
  done
  start mission "$ROOT" python -m swarm_search run "${mission_args[@]}"
  mission_pid=${pids[-1]}
  unset 'pids[-1]'
  printf 'Mission started. Dashboard http://127.0.0.1:8080/ | Ctrl-C requests landing.\n'
fi
printf 'Simulation processes started (not proof of healthy flight). Ctrl-C to stop. Logs: %s/logs\n' "$RUN"
while :; do
  if [[ -n $mission_pid ]] && ! kill -0 "$mission_pid" 2>/dev/null; then
    result=0
    wait "$mission_pid" || result=$?
    mission_pid=
    if (( result != 0 )) && ! grep -Fq 'Final mission status:' "$RUN/logs/mission.log"; then
      echo "Coordinator exited without a final landing report; keeping physics alive for ${landing_budget}s" >&2
      sleep "$landing_budget"
    fi
    exit "$result"
  fi
  for pid in "${pids[@]}"; do
    if ! kill -0 "$pid" 2>/dev/null; then
      printf 'Child %s exited; stopping owned process groups. Check logs.\n' "$pid" >&2
      exit 1
    fi
  done
  sleep 1
done
