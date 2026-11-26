#!/usr/bin/env bash
# Provision once per checkout/dependency revision, then run the full simulation.
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search}
source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || { echo 'Requires JetPack 6 / Ubuntu 22.04.' >&2; exit 1; }
mkdir -p "$PREFIX"
exec 8>"$PREFIX/jetson.lock"
flock -n 8 || { echo 'Another Jetson setup or simulation is running.' >&2; exit 1; }
cd "$ROOT"
signature=$( { printf '%s\n' "$ROOT"; sha256sum scripts/setup_jetson.sh scripts/download_detector.py config/jetson-constraints.txt pyproject.toml; } | sha256sum)
stamp="$PREFIX/jetson-install.sha256"
if [[ ! -f $stamp || $(<"$stamp") != "$signature" || ! -x $PREFIX/venv/bin/python ||
      ! -f $PREFIX/plugin-build/libArduPilotPlugin.so || ! -f $PREFIX/models/efficientdet_lite0.tflite ||
      ! -x $PREFIX/sources/ardupilot/build/sitl/bin/arducopter ]]; then
  bash scripts/setup_jetson.sh --install-deps
  printf '%s\n' "$signature" > "$stamp"
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
exec bash scripts/run_sim.sh --jetson
