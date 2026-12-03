# Verification protocol (written and committed before any replication run)

Written 2026-11-29 on Sirius' machine (WSL2, CPU, torch 1.9.1+cpu, 4 threads). The published results
were already known, so this is a replication, not a blind test. Code under test: `0fb54c4`, unmodified.

## A. Records (no model)
Recompute success and obstacle collision from every saved trajectory of the eight runs in the report's
table, with geometry code that does not import `obstacles.py`, and compare with the stored flags. Also check
that Diffuser methods share the same t=0 plan and the same motion before the obstacle appears.

## B. Replication of `main`
Same 50 scenarios, stored t=0 plans and configs. Only device/threads, output folder and
`replan_seed_offset` change.
- `rep0`: offset 500000 (original). Cross-machine check only; not new evidence.
- `rep1`, `rep2`: offsets 600000 and 700000 (new sampling noise for every replan).
- Methods: B0, B1, B2, ours (junctions), ours (corners), astar_line + lag, oracle.
  B0 and oracle do not sample, so they run in rep0 only.
- Population: the 29 longer-detour scenarios, after the original oracle exclusions (4 seeds).
- Primary: B2 vs ours (junctions), paired exact two-sided McNemar, separately in rep1 and rep2.
  **The result replicates if ours is ahead with p < 0.05 in both.**
- Everything else is descriptive. All runs are reported. rep1 and rep2 reuse the same scenarios, so the
  58 pairs are not independent and are never pooled into one test.

## Cannot be shown by this
New scenarios, the t=0 plan draw, other mazes, GPU behaviour, and the other implementation
(`xinyi/rerouting`) are outside this check.
