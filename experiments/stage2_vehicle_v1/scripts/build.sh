#!/usr/bin/env bash
set -eu
stage2_root="$(cd "$(dirname "$0")/.." && pwd)"
export PATH=/usr/bin:/bin
/usr/bin/cmake --fresh -S "$stage2_root" -B "$stage2_root/build" -DCMAKE_CXX_COMPILER=/usr/bin/g++
/usr/bin/cmake --build "$stage2_root/build" -j2
