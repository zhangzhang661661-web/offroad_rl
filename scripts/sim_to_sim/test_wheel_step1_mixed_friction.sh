#!/bin/bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
exec conda run --no-capture-output -n offroad_rl python -m src.sim_to_sim.test_wheel_step1_mixed_friction "$@"
