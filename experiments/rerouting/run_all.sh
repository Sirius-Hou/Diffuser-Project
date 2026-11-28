#!/bin/bash
# Rerouting pipeline: offline tests -> scenario check -> smoke (S1, every method, seed 0) ->
# R2 probe (B2, N=16) -> main comparison (5 scenarios x 10 seeds x 6 methods) -> analysis.
# Run from anywhere inside Linux/WSL:
#   bash experiments/rerouting/run_all.sh            # everything
#   bash experiments/rerouting/run_all.sh smoke      # stop after the smoke test
set -euo pipefail
# On macOS (Apple Silicon, MuJoCo-3 port of maze2d) use:  ECE780_RUNNER=run_mac.sh bash experiments/rerouting/run_all.sh
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN() { bash "$HERE/../common/setup/${ECE780_RUNNER:-run.sh}" "$@"; }
R=experiments/rerouting

echo "=== [1/6] offline tests (mock env + mock planner)"; RUN python $R/test_offline.py
echo "=== [2/6] scenario check (t_appear calibration: configs/pilot.json + make_scenarios.py --calibrate)"
RUN python $R/make_scenarios.py --check $R/scenarios.json
echo "=== [3/6] smoke test";                              RUN python $R/run_replan.py --config $R/configs/smoke.json
RUN python $R/analyze_replan.py $R/results/smoke
[ "${1:-}" = "smoke" ] && exit 0
echo "=== [4/6] R2 probe (B2, N=16)";                     RUN python $R/run_replan.py --config $R/configs/r2_probe.json
RUN python $R/analyze_replan.py $R/results/r2_probe
echo "=== [5/6] main comparison";                         RUN python $R/run_replan.py --config $R/configs/main.json
echo "=== [6/6] analysis";                                RUN python $R/analyze_replan.py $R/results/main
