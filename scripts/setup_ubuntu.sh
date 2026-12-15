#!/usr/bin/env bash
# No global shell changes; pass --install-deps to authorize apt installation.
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search}
JOBS=${JOBS:-1}
PLUGIN_REF=f116b03552d05c8d0b0bed5ed67033a1183121d1
AP_REF=2a3dc4b7bf2507120f7378a7b2fde73185e0c325
BRIDGE_REF=5a0f89660b5957a776c4f532ce89671015d59cab
source "$ROOT/scripts/platform.sh"
check_install_space
[[ ${SWARM_ALLOW_DOWNLOADS:-0} == 1 ]] || { echo 'Provisioning downloads require SWARM_ALLOW_DOWNLOADS=1.' >&2; exit 1; }
if [[ ${1:-} == --install-deps && $distro == lyrical ]]; then
  [[ -r /opt/ros/lyrical/setup.bash ]] || { echo 'Install ROS Lyrical for Resolute first.' >&2; exit 1; }
  sudo apt-get update
  sudo apt-get -y --no-remove --no-install-recommends install ros-lyrical-ros-gz ros-lyrical-gz-sim-vendor \
    git build-essential cmake pkg-config python3-dev python3-venv python3-pip python3-numpy python3-opencv \
    python3-lxml python3-yaml python3-pexpect python3-setuptools python3-psutil gawk ccache rapidjson-dev \
    libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev libxml2-dev libxslt1-dev
elif [[ ${1:-} == --install-deps && $distro == jazzy ]]; then
  [[ -r /opt/ros/jazzy/setup.bash ]] || { echo "Install ROS Jazzy for Noble first." >&2; exit 1; }
  packages=(ros-jazzy-ros-gz-bridge ros-jazzy-cv-bridge libgz-sim8-dev git build-essential cmake pkg-config
    python3-dev python3-venv python3-numpy python3-opencv python3-lxml python3-yaml python3-pexpect
    python3-setuptools python3-psutil gawk ccache rapidjson-dev libopencv-dev libgstreamer1.0-dev
    libgstreamer-plugins-base1.0-dev libxml2-dev libxslt1-dev)
  plan=$(LC_ALL=C apt-get -s --no-remove --no-install-recommends install "${packages[@]}") || exit 1
  printf '%s\n' "$plan"
  if ! grep -Fq '0 upgraded, 0 newly installed' <<<"$plan"; then
    sudo apt-get --no-remove --no-install-recommends install "${packages[@]}"
  fi
elif [[ ${1:-} == --install-deps ]]; then
  sudo apt-get update
  sudo apt-get -y --no-remove install ca-certificates curl software-properties-common
  sudo add-apt-repository -y universe
  if ! apt-cache show ros-humble-ros-base >/dev/null 2>&1; then
    release=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | /usr/bin/python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')
    tmp=$(mktemp -d)
    trap 'rm -f "$tmp/ros2-apt-source.deb"; rmdir "$tmp"' EXIT
    curl -fsSL "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$release/ros2-apt-source_${release}.jammy_all.deb" -o "$tmp/ros2-apt-source.deb"
    sudo dpkg -i "$tmp/ros2-apt-source.deb"
  fi
  if ! apt-cache show gz-harmonic >/dev/null 2>&1; then
    curl -fsSL https://packages.osrfoundation.org/gazebo.gpg | sudo tee /usr/share/keyrings/two-drone-gazebo.gpg >/dev/null
    printf 'deb [arch=%s signed-by=/usr/share/keyrings/two-drone-gazebo.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main\n' "$(dpkg --print-architecture)" | sudo tee /etc/apt/sources.list.d/two-drone-gazebo.list >/dev/null
  fi
  sudo apt-get update
  packages=(git build-essential cmake pkg-config python3-dev python3-venv python3-pip python3-lxml python3-empy python3-numpy python3-yaml python3-future python3-pexpect ccache g++ gawk rapidjson-dev libgz-sim8-dev libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gz-harmonic ros-humble-ros-base)
  packages+=(libtool libxml2-dev libxslt1-dev python3-setuptools python3-pyparsing python3-psutil)
  if apt-cache show ros-humble-ros-gzharmonic-bridge >/dev/null 2>&1; then
    packages+=(ros-humble-ros-gzharmonic-bridge)
  else
    packages+=(python3-colcon-common-extensions libgz-transport13-dev libgz-msgs10-dev ros-humble-ament-cmake ros-humble-rosidl-default-generators)
    for dep in actuator-msgs gps-msgs vision-msgs geometry-msgs nav-msgs rclcpp-components rosgraph-msgs sensor-msgs std-msgs tf2-msgs trajectory-msgs yaml-cpp-vendor; do
      packages+=("ros-humble-$dep")
    done
  fi
  # Never permit apt to solve dependencies by deleting existing packages.
  sudo apt-get -y --no-remove --no-install-recommends install "${packages[@]}"
elif [[ $# -gt 0 ]]; then
  printf 'Usage: bash scripts/setup_ubuntu.sh [--install-deps]\n' >&2; exit 2
fi
for tool in git cmake pkg-config python3; do command -v "$tool" >/dev/null || { printf 'Missing %s\n' "$tool" >&2; exit 1; }; done
[[ $distro == lyrical ]] || pkg-config --exists gz-sim8 || { printf 'Install Harmonic development packages; see README.md.\n' >&2; exit 1; }
mkdir -p "$PREFIX/sources"
clone_pin() {
  local url=$1 ref=$2 dest=$3
  if [[ ! -e $dest ]]; then
    git init "$dest"
    git -C "$dest" remote add origin "$url"
  fi
  if ! git -C "$dest" rev-parse --verify HEAD >/dev/null 2>&1; then
    [[ $(git -C "$dest" remote get-url origin) == "$url" ]] || { echo "Unexpected source at $dest" >&2; exit 1; }
    git -C "$dest" fetch --depth 1 origin "$ref"
    git -C "$dest" checkout --detach FETCH_HEAD
  fi
  [[ $(git -C "$dest" rev-parse HEAD) == "$ref" ]] || { printf 'Ref mismatch: %s; refusing overwrite.\n' "$dest" >&2; exit 1; }
  [[ -z $(git -C "$dest" status --porcelain --untracked-files=no) ]] || { printf 'Dirty checkout: %s\n' "$dest" >&2; exit 1; }
}
clone_pin https://github.com/ArduPilot/ardupilot_gazebo.git "$PLUGIN_REF" "$PREFIX/sources/ardupilot_gazebo"
clone_pin https://github.com/ArduPilot/ardupilot.git "$AP_REF" "$PREFIX/sources/ardupilot"
git -C "$PREFIX/sources/ardupilot" submodule update --init --recursive --depth 1
# Build only in this dedicated prefix, not an existing user ArduPilot installation.
export GZ_VERSION=$gazebo
set +u
source "/opt/ros/$distro/setup.bash"
set -u
if [[ $distro == humble ]] && ! dpkg-query -W -f='${Status}' ros-humble-ros-gzharmonic-bridge 2>/dev/null | grep -Fxq 'install ok installed'; then
  clone_pin https://github.com/gazebosim/ros_gz.git "$BRIDGE_REF" "$PREFIX/sources/ros_gz"
  mkdir -p "$PREFIX/bridge"
  (cd "$PREFIX/bridge" && CMAKE_BUILD_PARALLEL_LEVEL="$JOBS" MAKEFLAGS="-j$JOBS" colcon build \
    --base-paths "$PREFIX/sources/ros_gz/ros_gz_interfaces" "$PREFIX/sources/ros_gz/ros_gz_bridge" \
    --executor sequential --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release)
fi
cmake -S "$PREFIX/sources/ardupilot_gazebo" -B "$PREFIX/plugin-build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$PREFIX/plugin-build" --target ArduPilotPlugin -j "$JOBS"
if [[ ! -e $PREFIX/venv ]]; then /usr/bin/python3 -m venv --system-site-packages "$PREFIX/venv"; fi
# ROS rclpy and cv_bridge remain visible through system-site-packages.
source "$PREFIX/venv/bin/activate"
python -c 'import rclpy; from sensor_msgs.msg import Image; Image.__class__.__import_type_support__()'
if [[ $distro == jazzy ]]; then
  python - "$PREFIX/venv" <<'PY'
from pathlib import Path
import sys
if sys.version_info[:2] != (3, 12) or Path(sys.prefix).resolve() != Path(sys.argv[1]).resolve() or sys.base_prefix != '/usr':
    raise SystemExit('Expected the dedicated Ubuntu system-Python 3.12 venv')
PY
  python -m pip install -c "$ROOT/config/noble-constraints.txt" --only-binary=ai-edge-litert ai-edge-litert empy pexpect future lxml dronecan pymavlink MAVProxy
  python -m pip install -c "$ROOT/config/noble-constraints.txt" -e "$ROOT[flight]"
  python -c 'import cv2, numpy as np, rclpy; from cv_bridge import CvBridge; a=np.zeros((4,4,3), np.uint8); b=CvBridge(); assert np.array_equal(b.imgmsg_to_cv2(b.cv2_to_imgmsg(a,"rgb8")),a); cv2.cvtColor(a, cv2.COLOR_RGB2GRAY)'
elif [[ $distro == lyrical ]]; then
  python -c 'import sys, cv2; assert sys.version_info[:2] == (3,14)'
  python -m pip install --only-binary=ai-edge-litert -c "$ROOT/config/resolute-constraints.txt" ai-edge-litert 'empy==3.3.4' pexpect future lxml dronecan pymavlink MAVProxy
else
  python -m pip install -c "$ROOT/config/jammy-constraints.txt" 'numpy>=1.24,<2' 'empy==3.3.4' pexpect future lxml dronecan 'pymavlink==2.4.49' 'MAVProxy==1.8.71' 'opencv-python-headless<4.12' tflite-runtime
fi
(cd "$PREFIX/sources/ardupilot" && ./waf configure --board sitl && ./waf copter -j "$JOBS")
if [[ $distro == lyrical ]]; then
  python -m pip install -c "$ROOT/config/resolute-constraints.txt" -e "$ROOT[flight]"
elif [[ $distro == humble ]]; then
  python -m pip install -c "$ROOT/config/jammy-constraints.txt" -e "$ROOT[flight,vision]"
fi
python "$ROOT/scripts/download_detector.py" --output "$PREFIX/models/efficientdet_lite0.tflite" --verify-inference
PYTHONPATH="$ROOT/sim" python - <<'PY'
from pathlib import Path
from generate_world import HUMANS_REF, checkout
checkout(Path.home() / '.cache/two_drone_search/sources/gazebo_models',
         'https://github.com/osrf/gazebo_models.git', HUMANS_REF, 'person_standing')
PY
printf '\nBuild finished. Activate: source %q/venv/bin/activate\nLaunch: bash scripts/run_sim.sh --headless\n' "$PREFIX"
