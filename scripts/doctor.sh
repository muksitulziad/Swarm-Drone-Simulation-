#!/usr/bin/env bash
# Read-only prerequisites/conflict diagnostic. Never installs/removes packages.
set -u
failures=0
warn() { printf 'WARN: %s\n' "$*"; }
fail() { printf 'FAIL: %s\n' "$*"; failures=$((failures+1)); }
printf 'OS/kernel: '; uname -a
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source "$ROOT/scripts/platform.sh" || exit 1
echo "$PRETTY_NAME / $distro / $gazebo"
check_install_space || fail 'Insufficient provisioning space'
set +u
if [[ -r /opt/ros/$distro/setup.bash ]]; then source "/opt/ros/$distro/setup.bash"; else fail "Missing ROS $distro"; fi
[[ ! -f $PREFIX/bridge/install/local_setup.bash ]] || source "$PREFIX/bridge/install/local_setup.bash"
[[ ! -f $PREFIX/venv/bin/activate ]] || source "$PREFIX/venv/bin/activate"
set -u
printf 'Memory/disk:\n'; free -h; df -h "$HOME"
for tool in git cmake pkg-config gz ros2 setsid flock python3 mavproxy.py; do
  if command -v "$tool" >/dev/null; then printf 'OK: %s -> %s\n' "$tool" "$(command -v "$tool")"; else fail "Missing $tool (activate prefix venv and source ROS before doctor)"; fi
done
if command -v gz >/dev/null; then
  versions=$(gz sim --versions) || fail 'gz sim unavailable'
  echo "Gazebo Sim versions: $versions"
  major=8; [[ $gazebo != jetty ]] || major=10
  grep -Eq "(^|[[:space:]])${major}([.]|$)" <<<"$versions" || fail "Expected Gazebo Sim $major"
fi
if [[ $gazebo == harmonic ]] && command -v pkg-config >/dev/null; then pkg-config --modversion gz-sim8 || fail 'Harmonic gz-sim8 development package missing'; fi
packages=$(dpkg-query -W -f='${db:Status-Abbrev} ${binary:Package}\n' 2>/dev/null | grep '^ii  ' || true)
printf '%s\n' "$packages" | grep -E '(gz-|ignition|gazebo|ros-humble-ros-(gz|ign))' || true
if [[ $distro == humble ]] && printf '%s\n' "$packages" | grep -Eq '^ii  (ros-humble-ros-gz($|[^h])|ros-humble-ros-ign|gazebo11)'; then
  fail 'Default Humble/Fortress bridge or Gazebo Classic package found. Do not mix it with ros-humble-ros-gzharmonic; resolve manually.'
fi
if [[ ${IGN_GAZEBO_RESOURCE_PATH:-}${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-} != '' ]]; then warn 'Legacy IGN_GAZEBO_* paths set; use a clean shell to avoid Fortress contamination'; fi
printf 'Plugin path: %s\nResource path: %s\n' "${GZ_SIM_SYSTEM_PLUGIN_PATH:-unset}" "${GZ_SIM_RESOURCE_PATH:-unset}"
[[ -x $PREFIX/venv/bin/python ]] || fail "Missing venv at $PREFIX"
[[ -s $PREFIX/models/efficientdet_lite0.tflite ]] || fail 'Verified detector model missing'
if [[ $distro != humble ]]; then
  python3 -c 'from ai_edge_litert.interpreter import Interpreter; import cv2' || fail 'LiteRT or OpenCV missing'
fi
[[ -x $PREFIX/sources/ardupilot/build/sitl/bin/arducopter ]] || fail 'Dedicated-prefix SITL executable missing'
[[ -f $PREFIX/plugin-build/libArduPilotPlugin.so ]] || fail 'Dedicated-prefix ArduPilotPlugin library missing'
if command -v ros2 >/dev/null; then ros2 pkg prefix ros_gz_bridge || fail 'ROS Gazebo bridge missing'; fi
nvidia-smi -L || fail 'Check the existing NVIDIA driver'
if command -v ss >/dev/null; then
  printf 'Relevant listening ports (should be unused before launch):\n'
  ss -lntup | grep -E ':(5760|5770|9002|9012|14550|14560)\b' || true
fi
python3 -c 'import sys; print("Python:",sys.version); import rclpy, sensor_msgs.msg; print("ROS Python imports OK")' || fail 'ROS Python ABI/import failure; use the Ubuntu system Python system-site-packages venv'
if [[ $distro == jazzy ]]; then
  check_jazzy_sources || fail 'Pinned source verification failed'
  python3 -c 'import sys, cv2, numpy; from cv_bridge import CvBridge; assert sys.prefix != sys.base_prefix and sys.version_info[:2] == (3,12)' || fail 'Jazzy Python ABI mismatch'
  if [[ -s $PREFIX/models/efficientdet_lite0.tflite ]]; then
    python3 "$ROOT/scripts/download_detector.py" --output "$PREFIX/models/efficientdet_lite0.tflite" --verify-inference || fail 'Detector integrity or invocation failed'
  fi
fi
printf 'Doctor failures: %s. Rendering/flight still require runtime smoke tests.\n' "$failures"
[[ $failures == 0 ]]
