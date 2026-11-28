#!/bin/bash
# macOS counterpart of run.sh: runs a python command with the mj3 shims (MuJoCo 3 maze2d port).
#   bash experiments/common/setup/run_mac.sh python experiments/rerouting/run_replan.py --config ...
source "$(dirname "${BASH_SOURCE[0]}")/mac_env.sh"
cd "$DIFFUSER_REPO" || exit 1
if [ "$1" = "python" ]; then
  shift
  exec python -m experiments.common.mj3.run "$@"
fi
exec "$@"
