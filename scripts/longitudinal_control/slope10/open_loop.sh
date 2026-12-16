#!/bin/bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
/usr/bin/python3 "$ROOT/src/longitudinal_control/slope10/open_loop.py" "$@"
