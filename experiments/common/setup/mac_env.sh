#!/bin/bash
# Source this on macOS (Apple Silicon) to get the MuJoCo-3 runtime (no mujoco-py).
# Every path can be overridden by exporting it BEFORE sourcing.
#   ECE780_MAC_ENV   python env with torch, mujoco>=3, h5py, numpy<2, ...  (default <repo>/../artifacts/env)
#   D4RL_DATASET_DIR folder with maze2d-large-sparse-v1.hdf5            (default <repo>/../artifacts/d4rl)
_this="${BASH_SOURCE[0]}"
export DIFFUSER_REPO="${DIFFUSER_REPO:-$(cd "$(dirname "$_this")/../../.." && pwd)}"
_art="$(cd "$DIFFUSER_REPO/.." && pwd)/artifacts"
export ECE780_MAC_ENV="${ECE780_MAC_ENV:-$_art/env}"
export D4RL_DATASET_DIR="${D4RL_DATASET_DIR:-$_art/d4rl}"
export PATH="$ECE780_MAC_ENV/bin:$PATH"
export MPLBACKEND=Agg
export PYTHONPATH="$DIFFUSER_REPO:${PYTHONPATH:-}"
export ECE780_SIM=mj3
