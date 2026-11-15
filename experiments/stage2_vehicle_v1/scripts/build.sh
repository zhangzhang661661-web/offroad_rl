#!/usr/bin/env bash
set -eu
stage2_root="$(cd "$(dirname "$0")/.." && pwd)"
export PATH=/usr/bin:/bin
compiler=g++
if ! command -v g++ >/dev/null; then compiler="$stage2_root/scripts/cxx-local.sh"; fi
cmake --fresh -S "$stage2_root" -B "$stage2_root/build" -DCMAKE_CXX_COMPILER="$compiler" -DCMAKE_IGNORE_PREFIX_PATH=/home/allin/anaconda3
cmake --build "$stage2_root/build" -j2
