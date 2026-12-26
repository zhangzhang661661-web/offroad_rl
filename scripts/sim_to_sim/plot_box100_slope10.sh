#!/bin/bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
exec conda run --no-capture-output -n offroad_rl python -m src.sim_to_sim.plot_road configs/sim_to_sim/box100_slope10.yaml "$@"
