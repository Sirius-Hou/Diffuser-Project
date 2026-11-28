# ours + lag trigger on the main scenarios (exploratory)

Episodes finished: 29 of 29 in the primary population.

**ours+lag (Mac CPU) vs ours (VM)** (29 paired scenarios)

| | success | Wilson 95% CI | obstacle hit | median NFE | median planning time (s) |
|---|---|---|---|---|---|
| ours+lag (Mac CPU) | 26/29 | 74%-96% | 0 | 22784 | 334 |
| ours (VM) | 25/29 | 69%-95% | 0 | 22784 | 87 |

Only ours+lag (Mac CPU) succeeds: 1 [1010]; only ours (VM) succeeds: 0 []; exact McNemar p = 1.

**ours+lag (Mac CPU) vs astar_line+lag (VM)** (29 paired scenarios)

| | success | Wilson 95% CI | obstacle hit | median NFE | median planning time (s) |
|---|---|---|---|---|---|
| ours+lag (Mac CPU) | 26/29 | 74%-96% | 0 | 22784 | 334 |
| astar_line+lag (VM) | 29/29 | 88%-100% | 0 | 4352 | 25 |

Only ours+lag (Mac CPU) succeeds: 0 []; only astar_line+lag (VM) succeeds: 3 [1004, 1006, 1034]; exact McNemar p = 0.25.

Lag trigger never fired in 24 scenarios; in 21 of them the episode equals the VM ours episode (success and steps), as expected from the exact CPU pairing.
