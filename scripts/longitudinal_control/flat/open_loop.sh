#!/usr/bin/env bash
set -eu
project_root="$(cd "$(dirname "$0")/../../.." && pwd)"
exec /usr/bin/python3 "$project_root/src/longitudinal_control/flat/open_loop.py" "$@"
