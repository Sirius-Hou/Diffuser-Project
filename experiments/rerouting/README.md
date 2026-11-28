# Rerouting — check the plan before you hit the obstacle, reroute with A* when needed

| | |
|---|---|
| **Status** | Code complete, **verified offline only** (mock env + mock planner). Not yet run with MuJoCo + the real weights |
| **Project step** | Steps 2–3 of the roadmap: blocked-corridor B0, B1, B2, ours (chain / inpaint), Oracle |
| **Run everything** | `bash experiments/rerouting/run_all.sh` (`... smoke` stops after the smoke test) |
| **Offline check** | `python experiments/rerouting/test_offline.py` (numpy + matplotlib only, any OS) |

## 1. What this changes

The original main loop (`scripts/plan_maze2d.py` L57: `if t == 0`) plans **once** and follows `sequence[t+1]` forever, so it drives straight into a corridor that gets blocked mid-episode. `run_replan.py` replaces that loop:

```
env.reset(), set scenario start            (same as the original)
plan(): one 384-step plan, N = 1            (same as B0, so every method starts from the same plan)
loop t = 0..799:
    obstacle appears at t_appear            (known exactly from then on; the planner was not told)
    every k steps: collides(rest of the plan, known obstacles)?
        no  -> keep following
        yes -> best-of-N: sample N plans from the current state, keep a collision-free one
               all N collide -> A* on the maze grid minus the blocked cells, junction cells as waypoints
                                -> chain: plan leg by leg to each waypoint, or
                                -> inpaint: one plan with the waypoints' x-y pinned mid-horizon
               every new plan is checked again
    PD-track the current plan at index (t - plan_start)   <- restarts at every replan
```

"Partial vs full blockage" is never decided explicitly: if best-of-N finds a free sample it was partial; if all N collide we switch corridors.

### Methods (`--methods`)

| Method | When to replan | When blocked | Ladder step |
|---|---|---|---|
| `B0` | never | follows the plan into the obstacle | reference |
| `B1` | every k steps, unconditionally | best-of-N | + replanning |
| `B2` | when `collides()` predicts a hit (checked every k steps) | best-of-N, no maze map | + trigger |
| `ours_chain` | same as B2 | best-of-N; if all collide: A* + subgoal chaining | + map (main method) |
| `ours_inpaint` | same as B2 | best-of-N; if all collide: A* + x-y inpainting of waypoints | contribution 3 |
| `oracle` | — | A* on the known map (obstacle included from t = 0) + PD, no Diffuser | upper reference |

## 2. Mapping to the code-map document (問題 2, §2.2)

| # | Item | Where | Notes |
|---|---|---|---|
| 1 | Main loop | `rerouting/run_replan.py` (`EpisodeRunner`) | Original `scripts/plan_maze2d.py` and `b0_baseline/` untouched. Plan index restarts at each replan (`waypoint_action(plan, t - plan_t0, state)`). Records success, obstacle collision, wall contact, path length, replans, planning time (+ checks, triggers, A* calls, legs) |
| 2 | `plan()` wrapper | `common/planner.py` `FrozenDiffuserPlanner.plan(obs, goal, n, horizon, goal_mode, xy_waypoints)` | Rebuilds `cond = {0: state, H-1: goal}` every call; passes the horizon (rounded up to a multiple of 4). Default arguments = the exact original `Policy` call (B0 stays bit-identical) |
| 3 | Obstacles + `collides()` | `common/obstacles.py` | `Obstacle(cell, t_appear, frac)` = all or part of one cell. Exists only in our code (not a MuJoCo geom); entering it = collision (episode ends, `stop_on_collision`). Checks the rest of the plan, inflated by the ball radius; walls are not checked |
| 4 | Grid graph + `astar()` | `common/astar.py` | A* on `env.maze_arr` minus blocked cells. Waypoints: `greedy` (default, fewest junction cells such that Diffuser's natural shortest route between consecutive waypoints avoids the obstacle), `junctions` (every junction, literal), `turns` |
| 5 | x-y-only inpainting | `common/inpaint.py` | Copy of `p_sample_loop` that pins only columns x, y at intermediate steps; calls the frozen `p_sample`. The library `apply_conditioning` is not modified |
| 6 | Rendering | `common/render.py` | Obstacles (hatched before they appear), A* route, waypoints, replan points, collision point |
| 7 | New parameters (k, N, scenario) | `rerouting/configs/*.json` + CLI `--k --N --scenarios --methods --set key=value` | See §4 for why not `config/maze2d.py` |

Frozen and unchanged: `TemporalUnet`, θ, `GaussianDiffusion` math, normalizer, config pickles, trainer. `git diff main -- diffuser scripts config` is empty.

Small refactor: `waypoint_action` / `set_all_seeds` moved from `common/planner.py` to the torch-free `common/control.py` (re-exported by `planner.py`, code unchanged) so the loop can be tested without torch.

## 3. Scenarios (`scenarios.json`)

Goal fixed at (7, 9). Built in two steps:
1. `make_scenarios.py --write` keeps (start, obstacle) pairs where the obstacle is on **every** shortest route and ≥ 6 cells along it. All 117 valid pairs are in `scenario_candidates.csv`.
2. **Pilot selection and timing calibration** (`configs/pilot.json`: B0, seeds 100–104, which are not evaluation seeds, obstacle ignored), then `make_scenarios.py --calibrate results/pilot`. A scenario is kept only if obstacle-free B0 reaches the goal 5/5 **and** drives through the obstacle cell 5/5. `t_appear` = the earliest pilot step at which the ball is 3 cells (route distance) before the obstacle. That is ~85 steps of warning at the real pace (~28 steps/cell).

| Id | Start | Obstacle | t_appear | Shortest → detour (cells) | Type |
|---|---|---|---|---|---|
| S1 | (1, 1) | (5, 6) | 138 | 14 → 22 | full |
| S2 | (5, 4) | (5, 7) | 111 | 11 → 23 | full (start of the code-map example rollout) |
| S3 | (1, 3) | (4, 6) | 85 | 12 → 20 | full |
| S4 | (1, 3) | (4, 6), columns 45–100% of the cell | 85 | 12 → 12 | partial: covers where Diffuser drives, 0.45 gap left |

Rejected in piloting:
- Bottom-left starts such as (7, 1), (7, 2), (6, 2): B0 gets stuck on a wall 5/5 even without an obstacle (B0 finding F2).
- The (5, 9) corridor: Diffuser often takes the equally short alternative, so the obstacle is not in its way.
- A first version that used plan pace (B0 F1) gave only ~25 steps of warning. No planner, Oracle included, could avoid the obstacle.

Observation: in corridor cell (4, 6) Diffuser drives at column ≈ 6.0, not at the geometric centre 5.8. It learned integer-centred paths (the same 0.2 offset as in B0 §3). S4's box sits on that line.

The maze layout is a copy of d4rl's `LARGE_MAZE` (`maze_utils.LARGE_MAZE_LAYOUT`); `run_replan.py` asserts it equals `env.maze_arr`.

## 4. Design decisions and deviations

* **Parameters live in the experiment JSON, not `config/maze2d.py`.** The document suggested adding `k`, `N`, scenario to the `'plan'` dict so `utils/setup.add_extras` accepts them. Our runners don't use `utils.Parser`. They are config-driven like B0. So the same thing is done with JSON + CLI flags, and `--set key=value` rejects unknown keys like `add_extras` does. `config/` stays untouched.
* **Rendering extends `maze_utils.draw_maze`, not `Maze2dRenderer`.** `Maze2dRenderer` assumes cells span ±0.5 around the integer coordinate, which is 0.2 off the real geometry (B0 §3). Obstacle and collision drawings must line up with the verified geometry.
* **Every method makes the same t = 0 plan** (N = 1, H = 384, same seed), so the comparison is paired.
* **Leg horizons** (chain mode): `H = round4(clip(30 · cells / 0.94, 48, 384))`, scaled to the leg length per risk R3. A full-length leg would make the ball arrive only at ~360 steps per leg (B0 F1). **Diffuser was trained only at H = 384. Plan quality at shorter H is untested.** Tune `leg_steps_per_cell`, `leg_h_min`.
* **Leg ends** are pinned like the original `(x, y, 0, 0)` by default, so the ball slows down at each waypoint. `--set leg_end='"xy"'` pins only the position.
* **Inpainting times**: waypoint i is pinned at `0.94 · (H−1) · (A* cells to it / total cells)`.
* **B1 / B2 after "all collide"** keep the least-bad sample (latest first hit) and try again at the next check.
* **Blocked cells for A***: A* runs only after all N samples hit the obstacle, which means this planner cannot thread the gap. So every obstacle cell is deleted, partial ones included (`blocked_min_gap = inf`; doc: best-of-N succeeds = partial, all collide = change corridor). `--set blocked_min_gap=0.25` keeps partially blocked cells whose gap exceeds the ball diameter.
* **Oracle PD gains** `kp = 10, kd = 1`, switch radius 0.4. Tuned on the real sim without obstacles from 5 starts: all reach the goal, no wall contact. The first guess (1.5, 1.0) never converged.
* **Episodes stop** at the first obstacle entry (failure) or at success (`stop_on_success`, saves B1 replans). So `success_at_end` from B0 is not reported here.

## 5. Commands

From the repo root, inside Linux/WSL (same environment as B0):
```bash
bash experiments/rerouting/run_all.sh smoke
```
```bash
bash experiments/common/setup/run.sh python experiments/rerouting/run_replan.py --config experiments/rerouting/configs/main.json
```
```bash
bash experiments/common/setup/run.sh python experiments/rerouting/analyze_replan.py experiments/rerouting/results/main
```
Sweeps without editing configs, e.g. B2 vs ours on S3 with k = 10, N = 16:
```bash
bash experiments/common/setup/run.sh python experiments/rerouting/run_replan.py --config experiments/rerouting/configs/main.json --methods B2 ours_chain --scenarios S3 --k 10 --N 16 --out experiments/rerouting/results/s3_k10_n16
```

### Outputs
```
results/<run>/
  episodes/<scenario>_<method>_seedNNN.{json,npz,png}
      json: all metrics + events (obstacle_appears, collision_predicted, astar, waypoint_reached, ...)
            + plan_log (every Diffuser call: t, kind, H, N, n_free, time)
      npz : rollout_xy, contact, plans (concatenated) + plan_offsets + plan_start_steps, route_cells
  episodes.csv, summary.json, summary_by_method.csv, summary_by_scenario.csv, rerouting_overview.png, run_meta.json
```
`first_replan_free_fraction` in the summaries answers risk R2 directly: the share of the N samples drawn at the first replan that avoid the obstacle without a map. `configs/r2_probe.json` runs it with N = 16.

## 6. Verified so far

`test_offline.py` uses a point-mass env and a stand-in planner. The stand-in always follows a shortest route in the obstacle-free maze, like a model that can't see obstacles. The test passes:
- `collides`, partial-obstacle `blocked_cells`, A* (equal to BFS from all 46 free cells), waypoint safety, scenario validity;
- the full loop for every method on S1: B0 hits the obstacle; B2 cannot reroute without a map; both ours variants trigger at t ≥ 72, call A*, and reach the goal with no collision; Oracle succeeds;
- partial block (S5): best-of-N finds free samples without A*;
- the plan index restarts correctly after each replan; the plots render.

On the mock, ours (chain and inpaint) and Oracle succeed on all 5 scenarios, and B0/B1/B2 fail on the 4 full blocks. **This only checks the control flow. It says nothing about how the real Diffuser behaves.**

## 7. Not verified yet (do these first on the WSL machine)

1. `run_all.sh smoke`: real model + MuJoCo end to end. None of the torch/MuJoCo code paths have run yet.
2. `plan(..., horizon < 384)` and x-y inpainting with the real weights: do the plans look sane? Do they pass through the pinned x-y? (R3, R4)
3. Batched best-of-N timing for N = 4/8/16 (R5).
4. Whether `t_appear` values give the intended "ball ~2 cells before the obstacle" with real pacing.
5. Oracle PD gains (`oracle_kp`, `oracle_kd`) on the real dynamics.
