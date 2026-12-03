# B2 + lag trigger on the main scenarios (exploratory, after the results freeze)

Population: the 46 main scenarios no method excluded. B2_lag finished 46 of them. All VM CPU except ours_lag (Mac CPU, matches the VM seed by seed while no lag trigger fires).

Each row covers the scenarios that method finished; each pairwise test uses the scenarios both finished.

## longer detour: 29 scenarios

| method | finished | success | Wilson 95% CI | obstacle hit | lag replans (mean) | failures |
|---|---|---|---|---|---|---|
| B0 | 29 | 0/29 = 0% | 0%-12% | 27 | 0.0 | obstacle_collision 27, stuck_on_wall 2 |
| B1 | 29 | 14/29 = 48% | 31%-66% | 7 | 0.0 | obstacle_collision 7, timeout_still_moving 8 |
| B2 | 29 | 10/29 = 34% | 20%-53% | 13 | 0.0 | obstacle_collision 13, stuck_on_wall 6 |
| B2_lag | 29 | 14/29 = 48% | 31%-66% | 13 | 0.8 | obstacle_collision 13, timeout_still_moving 2 |
| ours | 29 | 25/29 = 86% | 69%-95% | 0 | 0.0 | stuck_on_wall 1, timeout_still_moving 3 |
| ours_lag | 29 | 26/29 = 90% | 74%-96% | 0 | 0.0 | timeout_still_moving 3 |
| astar_line_lag | 29 | 29/29 = 100% | 88%-100% | 0 | 0.0 |  |
| oracle | 29 | 29/29 = 100% | 88%-100% | 0 | 0.0 |  |

- B2_lag vs B2 (29 paired): only B2_lag 4 [1010, 1027, 1044, 1050], only B2 0 []; exact McNemar p = 0.125
- B2_lag vs B1 (29 paired): only B2_lag 5 [1038, 1043, 1044, 1048, 1052], only B1 5 [1017, 1022, 1030, 1034, 1046]; exact McNemar p = 1
- B1 vs B2 (29 paired): only B1 8 [1010, 1017, 1022, 1027, 1030, 1034, 1046, 1050], only B2 4 [1038, 1043, 1048, 1052]; exact McNemar p = 0.388
- ours vs B2_lag (29 paired): only ours 12 [1000, 1017, 1021, 1022, 1025, 1026, 1029, 1030, 1033, 1042, 1046, 1051], only B2_lag 1 [1010]; exact McNemar p = 0.00342
- ours_lag vs B2_lag (29 paired): only ours_lag 12 [1000, 1017, 1021, 1022, 1025, 1026, 1029, 1030, 1033, 1042, 1046, 1051], only B2_lag 0 []; exact McNemar p = 0.000488
- ours vs B1 (29 paired): only ours 13 [1000, 1021, 1025, 1026, 1029, 1033, 1038, 1042, 1043, 1044, 1048, 1051, 1052], only B1 2 [1010, 1034]; exact McNemar p = 0.00739
- ours vs B2 (29 paired): only ours 15 [1000, 1017, 1021, 1022, 1025, 1026, 1027, 1029, 1030, 1033, 1042, 1044, 1046, 1050, 1051], only B2 0 []; exact McNemar p = 6.1e-05

## same length: 17 scenarios

| method | finished | success | Wilson 95% CI | obstacle hit | lag replans (mean) | failures |
|---|---|---|---|---|---|---|
| B0 | 17 | 7/17 = 41% | 22%-64% | 9 | 0.0 | obstacle_collision 9, stuck_on_wall 1 |
| B1 | 17 | 11/17 = 65% | 41%-83% | 4 | 0.0 | obstacle_collision 4, timeout_still_moving 2 |
| B2 | 17 | 15/17 = 88% | 66%-97% | 1 | 0.0 | obstacle_collision 1, stuck_on_wall 1 |
| B2_lag | 17 | 16/17 = 94% | 73%-99% | 1 | 1.1 | obstacle_collision 1 |
| ours | 17 | 16/17 = 94% | 73%-99% | 0 | 0.0 | stuck_on_wall 1 |
| ours_lag | 17 | 17/17 = 100% | 82%-100% | 0 | 0.0 |  |
| astar_line_lag | 17 | 17/17 = 100% | 82%-100% | 0 | 0.0 |  |
| oracle | 17 | 17/17 = 100% | 82%-100% | 0 | 0.0 |  |

- B2_lag vs B2 (17 paired): only B2_lag 1 [1049], only B2 0 []; exact McNemar p = 1
- B2_lag vs B1 (17 paired): only B2_lag 6 [1003, 1011, 1012, 1023, 1049, 1053], only B1 1 [1009]; exact McNemar p = 0.125
- B1 vs B2 (17 paired): only B1 1 [1009], only B2 5 [1003, 1011, 1012, 1023, 1053]; exact McNemar p = 0.219
- ours vs B2_lag (17 paired): only ours 1 [1009], only B2_lag 1 [1049]; exact McNemar p = 1
- ours_lag vs B2_lag (17 paired): only ours_lag 1 [1009], only B2_lag 0 []; exact McNemar p = 1
- ours vs B1 (17 paired): only ours 5 [1003, 1011, 1012, 1023, 1053], only B1 0 []; exact McNemar p = 0.0625
- ours vs B2 (17 paired): only ours 1 [1009], only B2 0 []; exact McNemar p = 1

## all: 46 scenarios

| method | finished | success | Wilson 95% CI | obstacle hit | lag replans (mean) | failures |
|---|---|---|---|---|---|---|
| B0 | 46 | 7/46 = 15% | 8%-28% | 36 | 0.0 | obstacle_collision 36, stuck_on_wall 3 |
| B1 | 46 | 25/46 = 54% | 40%-68% | 11 | 0.0 | obstacle_collision 11, timeout_still_moving 10 |
| B2 | 46 | 25/46 = 54% | 40%-68% | 14 | 0.0 | obstacle_collision 14, stuck_on_wall 7 |
| B2_lag | 46 | 30/46 = 65% | 51%-77% | 14 | 0.9 | obstacle_collision 14, timeout_still_moving 2 |
| ours | 46 | 41/46 = 89% | 77%-95% | 0 | 0.0 | stuck_on_wall 2, timeout_still_moving 3 |
| ours_lag | 46 | 43/46 = 93% | 82%-98% | 0 | 0.0 | timeout_still_moving 3 |
| astar_line_lag | 46 | 46/46 = 100% | 92%-100% | 0 | 0.0 |  |
| oracle | 46 | 46/46 = 100% | 92%-100% | 0 | 0.0 |  |

- B2_lag vs B2 (46 paired): only B2_lag 5 [1010, 1027, 1044, 1049, 1050], only B2 0 []; exact McNemar p = 0.0625
- B2_lag vs B1 (46 paired): only B2_lag 11 [1003, 1011, 1012, 1023, 1038, 1043, 1044, 1048, 1049, 1052, 1053], only B1 6 [1009, 1017, 1022, 1030, 1034, 1046]; exact McNemar p = 0.332
- B1 vs B2 (46 paired): only B1 9 [1009, 1010, 1017, 1022, 1027, 1030, 1034, 1046, 1050], only B2 9 [1003, 1011, 1012, 1023, 1038, 1043, 1048, 1052, 1053]; exact McNemar p = 1
- ours vs B2_lag (46 paired): only ours 13 [1000, 1009, 1017, 1021, 1022, 1025, 1026, 1029, 1030, 1033, 1042, 1046, 1051], only B2_lag 2 [1010, 1049]; exact McNemar p = 0.00739
- ours_lag vs B2_lag (46 paired): only ours_lag 13 [1000, 1009, 1017, 1021, 1022, 1025, 1026, 1029, 1030, 1033, 1042, 1046, 1051], only B2_lag 0 []; exact McNemar p = 0.000244
- ours vs B1 (46 paired): only ours 18 [1000, 1003, 1011, 1012, 1021, 1023, 1025, 1026, 1029, 1033, 1038, 1042, 1043, 1044, 1048, 1051, 1052, 1053], only B1 2 [1010, 1034]; exact McNemar p = 0.000402
- ours vs B2 (46 paired): only ours 16 [1000, 1009, 1017, 1021, 1022, 1025, 1026, 1027, 1029, 1030, 1033, 1042, 1044, 1046, 1050, 1051], only B2 0 []; exact McNemar p = 3.05e-05

Check: lag trigger never fired in 23 episodes; 23 of them repeat the stored B2 (success and steps).

