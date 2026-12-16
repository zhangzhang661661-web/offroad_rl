#!/bin/bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
/usr/bin/python3 "$ROOT/src/longitudinal_control/slope10_flat/open_loop.py" "$@"
