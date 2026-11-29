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

## D. Window-stitched long plans past the budget (item B, 2026-11-29)

Written on the local branch `alec/ext/map-free` after the pilot below and **before** any sample of the test.
Committed before running the test. Code: `experiments/common/stitch.py`, `diag/stitch_long.py`.

**Hypothesis.** The hard limit (section A) is a limit of one H-step window, not of the model. Denoising a
sequence of length L > H on overlapping windows of the trained length H (stride 192; x0-hat averaged where
windows overlap; start and goal inpainted on the whole sequence) gives plans of about v·L cells that stay intact,
so detours longer than v·H can be drawn without a map and without training.

**Pilot (done, used only to pick the window-end mode).** No obstacle, Large, BFS distance 12/16/18 (no pair is
farther), 4 pairs × 32 samples. Rule fixed in the script before the pilot: the end mode with the higher intact share
for stitched 768 at d ≥ 18. Result: `x0` 0.89 vs `none` 0.39, so `x0` (inner window ends set to the previous step's
averaged x0-hat). Intact share at d = 16 / 18: plain 384 0.64 / 0.62, stitched 576 0.94 / 1.00, stitched 768
0.80 / 0.89 (`results/diag/stitch/summary.md`). Stitching was also seen to cost intactness inside the budget
(d = 12: plain 0.99, stitched 576 0.87).

**Test.** The 42 time-budget scenarios (E1 + E1r, one full obstacle, ball at rest at the centre of A), 64 samples
each on the Apple GPU, seed 950000 + 1000·k for scenario k (the same seed for every arm). Arms: plain 384 (trained
horizon), plain 768 (one piece, the model run on a sequence twice its trained length), stitched 576 (2 windows),
stitched 768 (3 windows), end mode `x0`. Scoring as `budget_sampling.score`: *valid* = intact (≤ 5 points in walls,
no jump ≥ 0.5) and clear of the obstacle.

**Checks** (L = the 18 scenarios whose route after blocking is ≥ 17 cells, total 17-27; v·768 ≈ 27):

- D1 (*stitching draws detours past the budget*): stitched 768 has ≥ 1 valid plan in at least 9 of the 18 L
  scenarios, and its pooled valid share in L is ≥ 5% (the stored E1/E1r plain 384 samples had 1/1152).
- D2 (*stitching, not only length*): in L, stitched 768 has ≥ 2× the pooled valid plans of one-piece 768 and more
  scenarios better than worse (exact sign test reported).
- Descriptive: stitched 576 in L (prediction: valid mostly where the route is ≤ 22 cells, v·576 ≈ 20-23); S groups
  (within budget) for all arms; P(≥ 1 valid) at the NFE of best-of-16 plain plans (a stitched sample costs 2 or 3
  plain ones); early rejection at step 32 on top.

Both pass → the hard limit is lifted map-free in one-shot sampling. A closed-loop test would follow (not part of
this section).

## C. Speciation-window guidance (item A, 2026-11-29)

Written on the local branch `alec/ext/map-free` after the pilot below and **before** any sample of the test.
Committed before running the test. Code: `experiments/common/guidance.py` (windows `first:K`, `range:a:b`,
variant `xt0`), `diag/speciation_guidance.py`.

**Hypothesis.** Hand-written obstacle guidance failed (Ken's guidance diagnostic: no plan moved to another corridor)
because it acts after the corridor is chosen. Guidance confined to the first denoising steps, before commitment,
changes the corridor and leaves the remaining unguided steps to make the plan coherent; the same push after
commitment, or at every step, tears the plan instead.

**What the smoke test and the pilot showed (done).**
- Pushing only x0-hat (variant `x0`) in the first 32 steps has no effect at all: the x0-hat hits at steps 32, 64,
  128 and the final plans are unchanged (2 scenarios × 32 samples). At high noise the posterior mean weighs x0-hat
  by about 0.004. Variant `xt0` therefore also shifts x_t by gain · sqrt(ᾱ_t) · (the x0-hat push).
- Pilot: 6 fresh S scenarios (the E1 generator with seed 20261129, no (A, G) pair of the 42), 32 samples each.
  Pooled valid of 192: none 42; x0 first:32 42; xt0 first:32 with gain 1 / 3 / 10 / 30 / 100: 45 / 45 / 49 / 52 / 56;
  xt0 first:64 gain 3 / 30: 47 / 61; xt0 every step gain 1: 47 with intact 53 vs 130 for none (torn plans).
  Rule: the primary arm is the speciation-window arm with the most pooled valid plans, xt0 first:64 gain 30.

**Test.** The 42 time-budget scenarios (E1 + E1r), 64 samples each on the Apple GPU, seed 960000 + 1000·k for
scenario k, the same for every arm (common random numbers; guided_sample draws its random numbers as planner.plan).
Arms, all xt0 with guide scale 3, guide margin 0.15, gain 30 unless none:
`none`; **`xt0_first64_g30`** (primary, steps 0-63); `xt0_first32_g30` (steps 0-31); `xt0_mid_g30` (steps 64-127:
as long, after commitment); `xt0_all_g30` (every step). Valid = intact and clear (`budget_sampling.score`).

**Checks** (S = the 24 within-budget scenarios, L = the 18 beyond):
- C1 (*timing*): S pooled valid of the primary ≥ 1.25× that of `xt0_mid_g30` and of `xt0_all_g30`.
- C2 (*guidance helps*): S pooled valid of the primary ≥ 1.25× `none`, and more scenarios better than worse
  (exact sign test reported).
- C3 (*hard limit*): L pooled valid share ≤ 2% for every arm.
- Descriptive: intact and torn ("split") counts, `xt0_first32_g30`, P(≥ 1 valid) with 16 samples (guidance adds no
  network evaluations), and early rejection at step 32 on top at the same NFE, compared with early rejection alone.

C1 and C2 pass → the timing account of the guidance failure is supported and speciation-window guidance is a
map-free improvement within the budget. C3 is expected to pass whatever C1 and C2 do.

## E. Window-stitched fallback in the closed loop (2026-11-29)

Written on the local branch `alec/ext/map-free` after section D's offline test and a 3-episode smoke test, and
**before** any episode of the test below. Committed before running the test. Code: method `b2_stitch` in
`run_blocked.py`, `experiments/common/stitch.py`; configs `configs/confirm_stitch.json`, `configs/confirm2_stitch.json`
(identical to `confirm.json` / `confirm2.json` except name, description and the `stitch` key).

**Question.** Section D showed that stitched plans of 576 steps contain valid detours past the budget offline
(56/1152 valid, 13/18 scenarios). Does this rescue closed-loop episodes beyond the budget, where b2_er (section B)
succeeded in 3/41 and B2 in 5/41?

**Method `b2_stitch`** (settings fixed from section D before the smoke test, not changed after it): b2_er, and when the
plan b2_er adopts on a replan is not *valid* (it hits the obstacle with the check margin 0.05, or it has > 5 points in
walls, or a step ≥ 0.5: the offline score of section D) and the episode still has ≥ 576 steps left
(800 − t − budget_slack_steps 40, so t ≤ 184), 16 stitched plans of 576 steps (2 windows of 384 at stride 192, end
mode `x0`, from the current state to the goal) are drawn and the first valid one is adopted; if none is valid,
b2_er's plan is kept. The torch random state (CPU and MPS) is restored after each stitched draw, so an episode whose
stitched draws are never adopted repeats b2_er's episode exactly. A stitched draw costs 16 × 2 × 256 = 8192 network
evaluations (2× a best-of-16 replan) and is counted in the episode's NFE and planning time.

**Smoke test (done, within-budget seeds, not in the population below).** Seeds 6004 and 6016 (no draw adopted):
success, steps and NFE equal to the stored b2_er episodes. Seed 6010: b2_er's plan at t = 140 hit the obstacle,
1 of 16 stitched plans was valid and adopted, success at step 692 (b2_er: stuck on a wall). A draw of 16 took 8 s
on the Apple GPU. Output in `results/diag/stitch/closed_loop_smoke`.

**Population.** The 41 beyond-budget scenarios of section B (route left ≥ 16 cells at t_appear, from the B2 rollout,
BFS around the blocked cell; seed 7043 has no route left): confirm 6011 6018 6021 6022 6023 6030 6041 6043 6044 6056
6062 6063 6069 6070 6076 6085 6088 6102 6114 6118 6119 6122 6123 6124 6125; confirm2 7000 7011 7018 7035 7038 7057
7067 7073 7081 7089 7091 7099 7104 7106 7109 7113. Route left 16-22 cells (15 at 16, 8 at 17, 8 at 18, 5 at 19,
1 at 20, 2 at 21, 2 at 22). Baselines: the stored b2_er and B2 episodes on the same scenarios (same t = 0 plans, same
replan seeds, Apple GPU).

**Checks.**
- E1 (primary, *the fallback rescues episodes past the budget*): b2_stitch succeeds in more of the 41 than b2_er,
  with an exact two-sided McNemar p < 0.05 on the discordant pairs.
- E2 (secondary): fewer obstacle collisions than b2_er in the 41.
- Descriptive: episodes with a stitched draw and with an adopted stitched plan, success given adoption, failure
  reasons, NFE and planning time, by route left (16-17, 18-19, ≥ 20); the comparison with B2.

A pass of E1 says that the hard limit is lifted map-free in the closed loop as well, at the cost of the extra draws.
A fail with stitched plans adopted but not followed (stuck on walls, collisions after adoption) would put the limit
in tracking long stitched plans; a fail with few adoptions would put it in the per-draw valid rate.

**Not part of this test.** The 198 within-budget scenarios may be run afterwards as a no-harm check (E3: b2_stitch
succeeds in at least as many of them as b2_er, discordant pairs reported). Its result does not change E1 or E2.

## F. Stitched fallback without the wall layout (2026-11-29)

Written on the local branch `alec/ext/map-free` after the result of section E (b2_stitch 29/41 vs b2_er 3/41) and
**before** any episode of the test below. Committed before running it. Configs `configs/confirm_stitch_nowall.json`,
`configs/confirm2_stitch_nowall.json` (section E's configs with `stitch.max_wall_points` null and output directory
`b2_stitch_nowall`).

**Question.** Section E's validity check counts plan points inside walls, so b2_stitch reads the wall layout (not to
search a route, only to reject torn plans). B2 and b2_er use only the obstacle. Does the gain remain when validity uses
nothing beyond what b2_er uses: clear of the obstacle (margin 0.05) and no step ≥ 0.5?

**Method.** `b2_stitch` with `max_wall_points` null; everything else as section E (same 41 scenarios, same seeds,
16 stitched plans of 576 steps, ≥ 576 steps left, random state restored). The check changes in two places: whether
b2_er's plan triggers the fallback, and which stitched plan is adopted.

**Expectation (stated before the test).** Lower than b2_stitch: b2_er's torn but clear plans no longer trigger the
fallback (b2_er had 10 stuck-on-wall failures in the 41), and a torn stitched plan without a long step can be adopted
(offline, the intact share of stitched 576 plans was 0.94-1.00 at route 16-18, so the second effect should be small).

**Checks.**
- F1 (primary): b2_stitch_nowall succeeds in more of the 41 than b2_er, exact two-sided McNemar p < 0.05. A pass says
  that the closed-loop gain needs no knowledge of the map beyond the obstacle, as for B2 and b2_er.
- Descriptive: paired with b2_stitch (what the wall check adds), fallback draws and adoptions, failure reasons.

Section E3 (the 198 within-budget scenarios, b2_stitch vs b2_er) is run in the same session, after this test, with
section E's settings.
