#!/usr/bin/env bash
# Provision once per checkout/dependency revision, then run the full simulation.
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search}
profile=${SWARM_DEVICE_PROFILE:-laptop}
case $profile in
  laptop|jetson) ;;
  *) echo "Unsupported device profile: $profile" >&2; exit 2 ;;
esac
install_only=0
if [[ ${1:-} == --install-only ]]; then install_only=1; shift; fi
[[ $# == 0 ]] || { echo 'Usage: bash scripts/laptop.sh [--install-only]' >&2; exit 2; }
source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || { echo 'Requires Ubuntu 22.04.' >&2; exit 1; }
mkdir -p "$PREFIX"
exec 8>"$PREFIX/provision.lock"
flock -n 8 || { echo 'Another setup or simulation is running.' >&2; exit 1; }
if [[ $profile == laptop ]]; then
  [[ $(dpkg --print-architecture) == amd64 ]] || { echo 'The laptop profile requires Ubuntu amd64.' >&2; exit 1; }
  export JOBS=${JOBS:-2}
  if ! nvidia-smi -L 2>/dev/null | grep -q '^GPU '; then
    sudo apt-get update
    sudo apt-get -y --no-remove install software-properties-common
    sudo add-apt-repository -y restricted
    sudo apt-get -y --no-remove install ubuntu-drivers-common
    sudo ubuntu-drivers install
    if ! nvidia-smi -L 2>/dev/null | grep -q '^GPU '; then
      echo 'The NVIDIA driver is not active. Reboot, complete Secure Boot key enrollment if prompted, then repeat the same command.' >&2
      exit 1
    fi
  fi
fi
cd "$ROOT"
signature=$( { printf '%s\n' "$ROOT"; sha256sum scripts/setup_ubuntu.sh scripts/download_detector.py config/jammy-constraints.txt pyproject.toml; } | sha256sum)
stamp="$PREFIX/$profile-install.sha256"
if [[ ! -f $stamp || $(<"$stamp") != "$signature" || ! -x $PREFIX/venv/bin/python ||
      ! -f $PREFIX/plugin-build/libArduPilotPlugin.so || ! -f $PREFIX/models/efficientdet_lite0.tflite ||
      ! -x $PREFIX/sources/ardupilot/build/sitl/bin/arducopter ]]; then
  bash scripts/setup_ubuntu.sh --install-deps
  printf '%s\n' "$signature" > "$stamp"
fi
if (( install_only )); then echo "Installation ready."; exit 0; fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
exec bash scripts/run_sim.sh "--$profile"
