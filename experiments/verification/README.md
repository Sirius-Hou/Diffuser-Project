# Verification of the main experiment (850 episodes rerun)

Rules: [PROTOCOL.md](PROTOCOL.md), committed before any run. Full tables: [results/summary.md](results/summary.md).
The design is Ken's `main`, code 0fb54c4 unmodified; same 50 scenarios, new sampling noise in rep1 and rep2.

**Pre-set criterion (ours_junctions ahead of B2 with p < 0.05 in BOTH rep1 and rep2): NOT MET.**

| 29 longer detours | published | rep0 (same seeds) | rep1 | rep2 |
|---|---|---|---|---|
| B1 | 14 | 14 | 16 | 11 |
| B2 | 10 | 10 | 12 | 10 |
| ours_junctions | 23 | 23 | 19 | 17 |
| ours_corners | 25 | 25 | 24 | 23 |
| astar_line + lag | 29 | 29 | 28 | 29 |
| junctions vs B2: only ours / only B2, McNemar p | 13 / 0, 0.0002 | 13 / 0, 0.0002 | 9 / 2, **0.065** | 9 / 2, **0.065** |
| corners vs B2 | 15 / 0 | 15 / 0 | 12 / 0, 0.0005 | 13 / 0, 0.0002 |

- rep0: success flags and step counts identical to the published run in 350/350 episodes. The published numbers are real.
- The direction (ours_junctions ahead of B2) holds in both new runs, but the published 13:0 was a favourable draw; the pre-registered
  primary effect is smaller than reported. Not significant here is not evidence of no effect: n is 29.
- ours_corners vs B2 holds in both new runs. It was not the primary comparison.
- rep1 and rep2 reuse the same scenarios and t=0 plans, so they are not pooled and say nothing about new scenarios.

Post hoc, NOT pre-registered: `posthoc_clusters.py` (sign-flip by blocked cell) and `posthoc_wall_plans.py` (accepted plans
that cross walls; correlational). Run with `PYTHONPATH=.`. Other commands: `bash experiments/verification/run_all.sh` (WSL, resumable), then
`python experiments/verification/analyze.py --collect` and `verify_records.py --runs experiments/verification/runs`.
