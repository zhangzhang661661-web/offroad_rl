#!/usr/bin/env bash
set -eu
project_root="$(cd "$(dirname "$0")/../.." && pwd)"
exec /usr/bin/python3 "$project_root/src/vehicle_validation/test_contact_drop.py"
