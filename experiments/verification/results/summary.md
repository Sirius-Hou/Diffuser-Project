Population: 29 longer-detour and 17 same-length scenarios (dropped [1005, 1007, 1013, 1039]).

| Run | Method | Longer detour (95% CI) | Same length | Obstacle hits (46) | Mean samples | Mean plan time (s) |
|---|---|---|---|---|---|---|
| published | B0 | 0/29 (0-12%) | 7/17 | 36 | 1.0 | 3.8 |
| rep0 | B0 | 0/29 (0-12%) | 7/17 | 36 | 1.0 | 3.8 |
| published | B1 | 14/29 (31-66%) | 11/17 | 11 | 83.4 | 100.1 |
| rep0 | B1 | 14/29 (31-66%) | 11/17 | 11 | 83.4 | 66.8 |
| rep1 | B1 | 16/29 (38-72%) | 11/17 | 15 | 82.7 | 61.9 |
| rep2 | B1 | 11/29 (23-56%) | 10/17 | 19 | 79.5 | 67.9 |
| published | B2 | 10/29 (20-53%) | 15/17 | 14 | 63.6 | 87.1 |
| rep0 | B2 | 10/29 (20-53%) | 15/17 | 14 | 63.6 | 59.1 |
| rep1 | B2 | 12/29 (26-59%) | 13/17 | 13 | 61.2 | 52.9 |
| rep2 | B2 | 10/29 (20-53%) | 14/17 | 13 | 55.3 | 49.5 |
| published | ours_junctions | 23/29 (62-90%) | 16/17 | 4 | 49.5 | 60.1 |
| rep0 | ours_junctions | 23/29 (62-90%) | 16/17 | 4 | 49.5 | 45.0 |
| rep1 | ours_junctions | 19/29 (47-80%) | 15/17 | 7 | 55.3 | 44.8 |
| rep2 | ours_junctions | 17/29 (41-74%) | 16/17 | 5 | 51.8 | 41.4 |
| published | ours_corners | 25/29 (69-95%) | 16/17 | 0 | 57.5 | 59.1 |
| rep0 | ours_corners | 25/29 (69-95%) | 16/17 | 0 | 57.5 | 43.5 |
| rep1 | ours_corners | 24/29 (65-92%) | 15/17 | 2 | 58.9 | 38.4 |
| rep2 | ours_corners | 23/29 (62-90%) | 16/17 | 1 | 52.0 | 35.9 |
| published | astar_line_lag | 29/29 (88-100%) | 17/17 | 0 | 14.9 | 22.7 |
| rep0 | astar_line_lag | 29/29 (88-100%) | 17/17 | 0 | 14.9 | 15.6 |
| rep1 | astar_line_lag | 28/29 (83-99%) | 17/17 | 1 | 14.9 | 15.7 |
| rep2 | astar_line_lag | 29/29 (88-100%) | 17/17 | 0 | 14.9 | 15.6 |
| published | oracle | 29/29 (88-100%) | 17/17 | 0 | 0.0 | 0.0 |
| rep0 | oracle | 29/29 (88-100%) | 17/17 | 0 | 0.0 | 0.0 |

| Run | Pair (longer detours) | only first | only second | exact McNemar p |
|---|---|---|---|---|
| published | ours_junctions vs B2 | 13 | 0 | 0.00024 |
| rep0 | ours_junctions vs B2 | 13 | 0 | 0.00024 |
| rep1 | ours_junctions vs B2 | 9 | 2 | 0.065 |
| rep2 | ours_junctions vs B2 | 9 | 2 | 0.065 |
| published | ours_corners vs B2 | 15 | 0 | 6.1e-05 |
| rep0 | ours_corners vs B2 | 15 | 0 | 6.1e-05 |
| rep1 | ours_corners vs B2 | 12 | 0 | 0.00049 |
| rep2 | ours_corners vs B2 | 13 | 0 | 0.00024 |
| published | B2 vs B1 | 4 | 8 | 0.39 |
| rep0 | B2 vs B1 | 4 | 8 | 0.39 |
| rep1 | B2 vs B1 | 4 | 8 | 0.39 |
| rep2 | B2 vs B1 | 6 | 7 | 1 |
| published | ours_corners vs ours_junctions | 4 | 2 | 0.69 |
| rep0 | ours_corners vs ours_junctions | 4 | 2 | 0.69 |
| rep1 | ours_corners vs ours_junctions | 5 | 0 | 0.062 |
| rep2 | ours_corners vs ours_junctions | 6 | 0 | 0.031 |
| published | astar_line_lag vs ours_corners | 4 | 0 | 0.12 |
| rep0 | astar_line_lag vs ours_corners | 4 | 0 | 0.12 |
| rep1 | astar_line_lag vs ours_corners | 4 | 0 | 0.12 |
| rep2 | astar_line_lag vs ours_corners | 6 | 0 | 0.031 |

**Protocol criterion (rep1 and rep2 both p < 0.05, ours ahead): NOT MET**

Same-seed agreement, rep0 vs published (success flag; steps identical):
- B0: 50/50; 50/50
- B1: 50/50; 50/50
- B2: 50/50; 50/50
- ours_junctions: 50/50; 50/50
- ours_corners: 50/50; 50/50
- astar_line_lag: 50/50; 50/50
- oracle: 50/50; 50/50

Per-scenario stability over rep0-rep2 (longer detours): always / sometimes / never successful
- B1: 6 / 15 / 8
- B2: 5 / 12 / 12
- ours_junctions: 13 / 11 / 5
- ours_corners: 19 / 8 / 2
- astar_line_lag: 28 / 1 / 0

Failure reasons, longer detours, rep1 + rep2:
- B1: obstacle_collision 23, timeout_still_moving 8
- B2: obstacle_collision 24, stuck_on_wall 12
- ours_junctions: obstacle_collision 12, stuck_on_wall 3, timeout_still_moving 7
- ours_corners: obstacle_collision 3, stuck_on_wall 3, timeout_still_moving 5
- astar_line_lag: obstacle_collision 1
