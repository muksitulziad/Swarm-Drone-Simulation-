#!/usr/bin/env bash
# No global shell changes; pass --install-deps to authorize apt installation.
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search}
JOBS=${JOBS:-2}
PLUGIN_REF=f116b03552d05c8d0b0bed5ed67033a1183121d1
AP_REF=2a3dc4b7bf2507120f7378a7b2fde73185e0c325
if [[ $(uname -s) != Linux ]]; then printf 'Requires Ubuntu 22.04 Linux (Jetson arm64 or amd64).\n' >&2; exit 1; fi
source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || { printf 'Requires Ubuntu 22.04.\n' >&2; exit 1; }
if [[ ${1:-} == --install-deps ]]; then
  if dpkg-query -W -f='${db:Status-Abbrev} ${binary:Package}\n' 2>/dev/null | grep -E '^ii  (ros-humble-ros-gz($|[^h])|ros-humble-ros-ign|gazebo11)' ; then
    printf 'Conflicting default Humble/Fortress or Classic packages found. Resolve manually; no packages removed.\n' >&2; exit 1
  fi
  sudo apt-get update
  packages=(git build-essential cmake pkg-config python3-dev python3-venv python3-pip python3-lxml python3-empy python3-numpy python3-yaml python3-future python3-pexpect ccache g++ gawk rapidjson-dev libgz-sim8-dev libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gz-harmonic ros-humble-ros-gzharmonic)
  # Never permit apt to solve dependencies by deleting existing packages.
  sudo apt-get --no-remove install "${packages[@]}"
elif [[ $# -gt 0 ]]; then
  printf 'Usage: bash scripts/setup_jetson.sh [--install-deps]\n' >&2; exit 2
fi
for tool in git cmake pkg-config python3; do command -v "$tool" >/dev/null || { printf 'Missing %s\n' "$tool" >&2; exit 1; }; done
pkg-config --exists gz-sim8 || { printf 'Install Harmonic development packages; see docs/INSTALL_JETSON.md.\n' >&2; exit 1; }
mkdir -p "$PREFIX/sources"
clone_pin() {
  local url=$1 ref=$2 dest=$3
  if [[ ! -e $dest ]]; then
    git init "$dest"
    git -C "$dest" remote add origin "$url"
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
export GZ_VERSION=harmonic
cmake -S "$PREFIX/sources/ardupilot_gazebo" -B "$PREFIX/plugin-build" -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build "$PREFIX/plugin-build" --target ArduPilotPlugin -j "$JOBS"
if [[ ! -e $PREFIX/venv ]]; then python3 -m venv --system-site-packages "$PREFIX/venv"; fi
# ROS rclpy and cv_bridge remain visible through system-site-packages.
source "$PREFIX/venv/bin/activate"
python -m pip install -c "$ROOT/config/jetson-constraints.txt" 'numpy>=1.24,<2' 'empy==3.3.4' pexpect future lxml 'pymavlink==2.4.49' 'MAVProxy==1.8.71' 'opencv-python-headless<4.12'
(cd "$PREFIX/sources/ardupilot" && ./waf configure --board sitl && ./waf copter -j "$JOBS")
python -m pip install -c "$ROOT/config/jetson-constraints.txt" -e "$ROOT[flight,vision]"
python "$ROOT/sim/generate_world.py" --upstream "$PREFIX/sources/ardupilot_gazebo" --output "$ROOT/run"
printf '\nBuild finished. Activate: source %q/venv/bin/activate\nLaunch: bash scripts/run_sim.sh --headless\n' "$PREFIX"
