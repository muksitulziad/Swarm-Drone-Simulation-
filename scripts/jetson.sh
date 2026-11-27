#!/usr/bin/env bash
export SWARM_DEVICE_PROFILE=jetson
exec bash "$(dirname "${BASH_SOURCE[0]}")/laptop.sh" "$@"
