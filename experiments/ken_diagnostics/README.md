# Rerun of Ken's diagnostics, and two new tests

Branch `sirius/ken-diagnostics`, on top of `ken/rerouting` 161a61c (2026-11-28). Nothing of Ken's code or results is modified.
Rules were committed before the runs: [PROTOCOL.md](PROTOCOL.md). Numbers: [results/summary.md](results/summary.md),
[results/rerun_comparison.txt](results/rerun_comparison.txt).

## 1. Rerun: reproduces

Stored outputs were deleted in a separate worktree and regenerated with the original scripts and seeds.

| Part | Result |
|---|---|
| E0, E1, E1r (3264 plans) | 9792/9792 flags (intact, valid, via_b) equal to the published ones |
| F3, F4, F5 | 24/24, 24/24, 10/10 scenarios: compared outputs identical |
| E2, F1, F2, F6, F7, closed-loop analysis | recomputed; `summary.md` and `closed_loop.md` text identical |
| Every decision rule | same |

What this does not show: same seeds test the code and the records, not sampling luck. The new-scenario evidence is P1.
E1 ran on the CPU; E0, E1r, F3-F5 with the U-Net on the GPU. `summarize_corridor.py` needs Python >= 3.10
(`statistics.correlation`), so it fails in the project's Python 3.8 environment.

## 2. P1: is it length, or the blocked cell? Length (rule passed)

In E1 + E1r, 11 of 12 L-small scenarios block (3,2) or (3,3) and all L-large block (4,6), so length and location were
confounded. 78 new scenarios, 13 blocked cells, each with short / middle / long routes: short 285/832 valid, long **1/832**;
short > long in **13/13** cells (sign p = 0.0002).

Descriptive: the valid share falls at 14-15 cells (14: 37/256, 15: 1/160, 16: 0/416), earlier than the "about 16" of E0.
E0 has no obstacle and measures whether a plan stays intact; P1 measures whether a *detour* is drawn. They are different
quantities, so one number should not be quoted for both. Only 5-13 scenarios per length; (3,3) short is itself 1/64.

## 3. P2: cannot represent, or cannot sample? Partial (by the rule)

18 long scenarios, denoising started from the noised detour (the map is used), k = 128 of 256 steps left, 16 plans each:

| | valid plans | executed successfully |
|---|---|---|
| plain sampling, 384 (E1 + E1r) | 1/1152 | not executed |
| warm start, 384 | 55/288 = 19% | **3/288** |
| warm start, 576 (two windows) | 251/288 = 87% | **216/288** |
| hand route without the network, 384 / 576 | 18/18, 18/18 | 15/18, **18/18** |

576 vs 384, executed success by scenario: better 17, worse 0, tie 1 (p = 1.5e-5).

- "One 384-step plan *cannot* draw a long route" is too strong: started near one, 19% stay valid (k = 64: 56%, k = 192: 1.4%).
  "Plain sampling almost never draws it" is right.
- Even valid 384-step plans mostly fail when executed, while the hand route at the same speed succeeds in 15/18. So the 384
  failures are not only a physical speed limit; the denoised plan loses some executability. The cause was not isolated.
- With 576 steps both problems largely go away. Window stitching is Alec's idea (alec/ext/map-free, map-free there, 56/1152
  valid for stitched 576); here it is combined with a warm start, which needs the map.
- The hand route alone does better than any warm start. **P2 is an explanation, not a better planner than A*.**
- 27- and 24-cell routes still fail mostly at 576 (0/16 and 4/16).

Failures were not re-tuned. Plans start at rest with the obstacle present from step 0; this is not the closed loop.
The 288 plans share 18 scenarios and few blocked cells, so only the by-scenario sign test is inferential.

## 4. GPU (RTX 5080)

The project environment (Python 3.8, torch 1.9.1) cannot use an RTX 50 card. `gpu_run.py` runs offline-sampling scripts
unmodified on Windows python with torch 2.10 + CUDA 12.8: only the U-Net forward pass is on the GPU, the sampler and the
random numbers stay on the CPU, and the plans match the CPU ones (4608/4608 E1 flags). About 11 s instead of about 140 s per 64 plans
(5 CPU threads, machine shared with other runs). No change to `diffuser/` or the environment.
Not covered: scripts that step the simulator or read the dataset (closed loop, P2, E2, F2, F6, F7).
A pitfall: `torch.randn_like` fills in memory order, so a sampler that calls `torch.randn(shape)` instead draws different plans.

## Reproduce

```bash
bash experiments/common/setup/run.sh python experiments/ken_diagnostics/dump_frozen.py logs/frozen.pt   # WSL, once
python experiments/ken_diagnostics/gpu_offline.py --weights logs/frozen.pt --exp e1 --n 24             # Windows: GPU = CPU check
python experiments/ken_diagnostics/gpu_run.py experiments/ken_diagnostics/run_new.py --exp p1          # Windows
bash experiments/common/setup/run.sh python experiments/ken_diagnostics/run_new.py --exp p2            # WSL
python experiments/ken_diagnostics/analyze_new.py
GPU_REPO=<worktree> FROZEN_PT=<frozen.pt> python experiments/ken_diagnostics/gpu_run.py experiments/blocked/diag/budget_sampling.py --exp e1
python experiments/ken_diagnostics/compare_rerun.py --rerun <worktree>
```
