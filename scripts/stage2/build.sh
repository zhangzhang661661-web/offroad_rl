#!/usr/bin/env bash
set -eu
project_root="$(cd "$(dirname "$0")/../.." && pwd)"
export PATH=/usr/bin:/bin
/usr/bin/cmake --fresh -S "$project_root" -B "$project_root/build" -DCMAKE_CXX_COMPILER=/usr/bin/g++
/usr/bin/cmake --build "$project_root/build" -j2
