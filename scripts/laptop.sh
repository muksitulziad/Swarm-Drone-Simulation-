#!/usr/bin/env bash
# Provision once per checkout/dependency revision, then run the full simulation.
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search}
install_only=0
if [[ ${1:-} == --install-only ]]; then install_only=1; shift; fi
[[ $# == 0 ]] || { echo 'Usage: bash scripts/laptop.sh [--install-only]' >&2; exit 2; }
source "$ROOT/scripts/platform.sh"
mkdir -p "$PREFIX"
exec 8>"$PREFIX/provision.lock"
flock -n 8 || { echo 'Another setup or simulation is running.' >&2; exit 1; }
[[ $(dpkg --print-architecture) == amd64 ]] || { echo 'The laptop profile requires Ubuntu amd64.' >&2; exit 1; }
export JOBS=${JOBS:-1}
if ! nvidia-smi -L 2>/dev/null | grep -q '^GPU '; then
  echo 'NVIDIA driver unavailable. Check nvidia-smi before launching.' >&2
  exit 1
fi
cd "$ROOT"
signature=$( { printf '%s\n' "$ROOT"; sha256sum scripts/platform.sh scripts/setup_ubuntu.sh scripts/download_detector.py config/*-constraints.txt pyproject.toml; } | sha256sum)
stamp="$PREFIX/laptop-install.sha256"
need_bridge=0
if [[ $distro == jazzy ]] && ! dpkg-query -W -f='${Status}' ros-jazzy-ros-gz-bridge 2>/dev/null | grep -Fxq 'install ok installed'; then
  need_bridge=1
fi
if [[ $need_bridge == 1 || ! -f $stamp || $(<"$stamp") != "$signature" || ! -x $PREFIX/venv/bin/python ||
      ! -f $PREFIX/plugin-build/libArduPilotPlugin.so || ! -f $PREFIX/models/efficientdet_lite0.tflite ||
      ! -x $PREFIX/sources/ardupilot/build/sitl/bin/arducopter ]]; then
  bash scripts/setup_ubuntu.sh --install-deps
  printf '%s\n' "$signature" > "$stamp"
fi
if (( install_only )); then echo "Installation ready."; exit 0; fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
exec bash scripts/run_sim.sh --laptop
