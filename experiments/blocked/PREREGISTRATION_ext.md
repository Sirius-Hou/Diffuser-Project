# Pre-registration: budget law across horizons, and a confirmatory test of early rejection

Written 2026-11-28 on the local branch `alec/report/ieee`, after computing the training-data statistics below and
**before** any model sample of either experiment. Committed before running. Anything not listed here is
reported as exploratory.

## A. Budget law across horizons (item 7)

**Hypothesis.** A frozen Diffuser plans paths whose length is set by its training data: about v·H cells,
where v is the median distance the ball moves per step in that maze's dataset and H the trained horizon.
Routes much longer than v·H cannot be drawn in one plan.

**Data-only predictions** (`results/diag/budget_law/windows.json`, computed before sampling):

| maze | H | v (cells/step) | v·H (cells) | window arc p50 / p99 / max | longest route (BFS) |
|---|---|---|---|---|---|
| U-Maze | 128 | 0.0323 | 4.1 | 3.9 / 4.6 / 4.9 | 6 |
| Medium | 256 | 0.0321 | 8.2 | 8.0 / 8.9 / 9.5 | 11 |
| Large | 384 | 0.0356 | 13.7 | 13.2 / 14.5 / 15.2 | about 30 |

**Protocol** (`diag/budget_law.py --mode sample`, Apple GPU): no obstacle; ball at rest at the centre of a
start cell A, goal G at rest (the original inpainting). For each BFS distance d, up to 8 (A, G) pairs drawn with
a fixed seed, 32 samples each. A plan is *intact* if it has at most 5 points inside walls and no jump of 0.5
or more (the time-budget E0 rule). Same protocol for all three mazes, Large included.

**Checks** (each pass/fail; Large is the reference measured in the same run):

1. *Length scales with v·H.* Let r_len = (median plan arc length over d ≤ v·H/2) / (v·H). U-Maze and Medium
   each have r_len within ±25% of Large's.
2. *Break point scales with v·H.* Let d50 be the first distance whose intact share is below 0.5. With
   r_break = d50(Large) / (v·H)(Large), U-Maze and Medium each have d50 within ±1 cell of r_break · v·H. If a
   maze never drops below 0.5, its check fails.
3. *No break inside the budget.* Every distance d ≤ floor(v·H) has intact share ≥ 0.5, in all three mazes.

All three pass → the law is supported. Report every check whatever the outcome.

## B. Confirmatory test of early rejection (item 6)

**Hypothesis.** Early rejection (B2-ER: B2 whose replans drop particles whose x0-hat hits the obstacle at
denoising step 32 of 256, chunks of 16, NFE budget of best-of-16) helps where the soft limit applies (the route
left fits in one plan) and not where the hard limit applies.

**Scenarios.** A new set, `configs/confirm.json`: the main generator and settings (full blockage, random goal at
least 8 cells away, t_appear ∈ {60, 100, 140}, detour must exist and fit), seeds from 6000 (no overlap with any
earlier set), 120 scenarios, t=0 plans drawn on the Apple GPU. Methods: B2 and b2_er only, both on the Apple GPU,
same scenarios and seeds. The b2_er code and settings are those of the exploratory run (`main_mps_er`),
unchanged.

**Groups.** Route left = BFS cells from the ball's cell at t_appear (identical for both methods, since they
execute the same t=0 plan until then) to the goal with the obstacle cell blocked.
*Within budget*: route left ≤ 15. *Beyond budget*: ≥ 16. Excluded: scenarios where the obstacle appears on the
ball (identical for both methods).

**Primary test (one).** Within budget: success of B2-ER vs. B2, paired, two-sided exact McNemar, α = 0.05.
Prediction: B2-ER succeeds more often.

**Secondary (descriptive).** Beyond budget: success of both, discordant pairs (prediction: no clear
difference). NFE per episode, obstacle collisions, failure reasons, in both groups.

**Analysis code.** `analyze_ext.py confirm`, written before the run.

## Amendment 1 (2026-11-28, before any analysis of section B)

Written while the first confirm batch was still running and **before any of its outcomes were analysed or
inspected** (only episode counts were checked). Reason: 120 scenarios leave about 85 within budget, which is
likely too few to detect an effect of the size seen in the exploratory run.

- **Second batch.** `configs/confirm2.json`: same generator and settings as `confirm.json`, seeds from 7000
  (no overlap with any earlier set), 120 scenarios; B2 and b2_er on the Apple GPU, settings unchanged.
- **Primary test (replaces the one above).** Within budget, pooled over both batches (about 240 scenarios):
  B2-ER vs. B2, two-sided exact McNemar, α = 0.05. Each batch is also reported on its own (descriptive).
- Everything else in section B is unchanged.

## Exploratory follow-up to section A (labelled exploratory; does not change the checks above)

After the section-A checks were judged, a higher-precision resampling near the break points: U-Maze all
distances with 256 samples per pair, Large distances 14-19 with 128 samples per pair, other seeds
(`budget_law.py --mode sample --tag hi`). Reported separately as exploratory.
