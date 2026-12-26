#!/usr/bin/env bash
set -eu
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
exec /usr/bin/python3 "$ROOT/src/longitudinal_control/slope10/plot_open_loop.py" "$@"
