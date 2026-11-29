# mac_check: Ken's blocked-corridor code on macOS (MuJoCo 3 shim), compared with the Lima VM

Added 2026-11-28 on the local branch `alec/ext/mac-runner`. Same `scenarios.json` and `plans0.npz` as `results/main`.

- Runtime: Apple M3 Pro, CPU, torch 2.5.1, mujoco 3.2.6, through `experiments/common/mj3` (no mujoco-py, d4rl or gym;
  `bash experiments/common/setup/run_mac.sh python experiments/blocked/run_blocked.py --config experiments/blocked/configs/mac_check.json --method B0`).
- **B0, all 50 main scenarios: outcome identical in 50/50, step count identical in 50/50** (`B0/`).
- **ours (corners), seeds 1004, 1026, 1042: success, steps (800 / 543 / 676) and samples drawn (121 / 81 / 113) identical**
  to the VM (`ours/`). CPU sampling draws the same random numbers on both machines, so Mac CPU runs pair seed by seed
  with the VM results.
- Speed: about 3x slower than the VM per episode at 2 threads (289-305 s vs 77-111 s of planning).
  `device: mps` is ~17x faster than the VM CPU (64 samples in 12 s) but draws different random numbers, so MPS runs
  do not pair with the VM runs; use it only where a run makes its own baseline.
