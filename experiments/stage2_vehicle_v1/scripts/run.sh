#!/usr/bin/env bash
set -eu
stage2_root="$(cd "$(dirname "$0")/.." && pwd)"
export GZ_SIM_RESOURCE_PATH="$stage2_root/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$stage2_root/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_PARTITION=offroad_stage2_v1
exec gz sim --seed 42 -v 4 "$stage2_root/worlds/flat.sdf" "$@"
