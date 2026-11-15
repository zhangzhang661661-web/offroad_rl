#!/usr/bin/env bash
set -eu
stage2_root="$(cd "$(dirname "$0")/.." && pwd)"
exec "$stage2_root/toolchain/root/usr/bin/x86_64-linux-gnu-g++-13" -B"$stage2_root/toolchain/root/usr/libexec/gcc/x86_64-linux-gnu/13/" -B/usr/lib/gcc/x86_64-linux-gnu/13/ -isystem /usr/include/c++/13 -isystem /usr/include/x86_64-linux-gnu/c++/13 -isystem /usr/include/c++/13/backward "$@"
