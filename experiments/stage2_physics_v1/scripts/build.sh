#!/usr/bin/env bash
set -eu
root="$(cd "$(dirname "$0")/.." && pwd)"
export PATH=/usr/bin:/bin
bash "$root/../stage2_vehicle_v1/scripts/build.sh"
/usr/bin/cmake -S "$root" -B "$root/build" -DCMAKE_CXX_COMPILER=/usr/bin/g++
/usr/bin/cmake --build "$root/build" -j2
