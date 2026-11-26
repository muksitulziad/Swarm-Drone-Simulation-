#!/usr/bin/env bash
# Read-only prerequisites/conflict diagnostic. Never installs/removes packages.
set -u
failures=0
warn() { printf 'WARN: %s\n' "$*"; }
fail() { printf 'FAIL: %s\n' "$*"; failures=$((failures+1)); }
printf 'OS/kernel: '; uname -a
if [[ $(uname -s) != Linux ]]; then
  fail 'Requires native Ubuntu 22.04 Linux; native Windows cannot execute this stack.'
  exit 1
fi
[[ ! -f /etc/os-release ]] || { source /etc/os-release; printf 'Distribution: %s\n' "$PRETTY_NAME"; [[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || fail 'Expected Ubuntu 22.04'; }
arch=$(dpkg --print-architecture)
printf 'Architecture: %s\n' "$arch"
[[ $arch == arm64 || $arch == amd64 ]] || fail 'Only arm64/amd64 documented'
printf 'Memory/disk:\n'; free -h; df -h "$HOME"
[[ ! -f /etc/nv_tegra_release ]] || { printf 'Jetson L4T: '; tr '\n' ' ' < /etc/nv_tegra_release; printf '\n'; }
for tool in git cmake pkg-config gz ros2 setsid flock python3 mavproxy.py; do
  if command -v "$tool" >/dev/null; then printf 'OK: %s -> %s\n' "$tool" "$(command -v "$tool")"; else fail "Missing $tool (activate prefix venv and source ROS before doctor)"; fi
done
if command -v gz >/dev/null; then gz sim --versions || fail 'gz sim unavailable'; fi
if command -v pkg-config >/dev/null; then pkg-config --modversion gz-sim8 || fail 'Harmonic gz-sim8 development package missing'; fi
packages=$(dpkg-query -W -f='${db:Status-Abbrev} ${binary:Package}\n' 2>/dev/null | grep '^ii  ' || true)
printf '%s\n' "$packages" | grep -E '(gz-|ignition|gazebo|ros-humble-ros-(gz|ign))' || true
if printf '%s\n' "$packages" | grep -Eq '^ii  (ros-humble-ros-gz($|[^h])|ros-humble-ros-ign|gazebo11)'; then
  fail 'Default Humble/Fortress bridge or Gazebo Classic package found. Do not mix it with ros-humble-ros-gzharmonic; resolve manually.'
fi
if [[ ${GZ_VERSION:-harmonic} != harmonic ]]; then fail "GZ_VERSION=${GZ_VERSION}; must be harmonic"; fi
if [[ ${IGN_GAZEBO_RESOURCE_PATH:-}${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-} != '' ]]; then warn 'Legacy IGN_GAZEBO_* paths set; use a clean shell to avoid Fortress contamination'; fi
printf 'Plugin path: %s\nResource path: %s\n' "${GZ_SIM_SYSTEM_PLUGIN_PATH:-unset}" "${GZ_SIM_RESOURCE_PATH:-unset}"
PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search}
[[ -x $PREFIX/sources/ardupilot/build/sitl/bin/arducopter ]] || fail 'Dedicated-prefix SITL executable missing'
[[ -f $PREFIX/plugin-build/libArduPilotPlugin.so ]] || fail 'Dedicated-prefix ArduPilotPlugin library missing'
if command -v ros2 >/dev/null; then ros2 pkg prefix ros_gz_bridge || fail 'ROS Harmonic bridge missing'; fi
if command -v nvidia-smi >/dev/null; then nvidia-smi || warn 'nvidia-smi failed; on Jetson inspect EGL/tegrastats'; fi
if command -v ss >/dev/null; then
  printf 'Relevant listening ports (should be unused before launch):\n'
  ss -lntup | grep -E ':(5760|5770|9002|9012|14550|14560)\b' || true
fi
python3 -c 'import sys; print("Python:",sys.version); import rclpy, sensor_msgs.msg; print("ROS Python imports OK")' || fail 'ROS Python ABI/import failure; use Ubuntu Python3.10 system-site-packages venv'
printf 'Doctor failures: %s. Rendering/flight still require runtime smoke tests.\n' "$failures"
[[ $failures == 0 ]]
