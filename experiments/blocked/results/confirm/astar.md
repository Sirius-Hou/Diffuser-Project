# Map-based methods on the confirm scenarios (exploratory, after the results freeze)

Scenarios with B2, b2_er and b2_stitch: 239. Map-based episodes finished: astar_line_lag 239, ours_lag 164.
astar_line_lag and ours_lag: VM CPU; the others: Apple GPU (stored). Same scenarios and t=0 plans; pairing by scenario.

Note: a row covers only the scenarios that method has finished; each pairwise test uses the scenarios both methods finished.

## beyond budget (route left >= 16): 41 scenarios

| method | finished | success | Wilson 95% CI | obstacle hit | used A* | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|---|---|
| astar_line_lag | 41 | 40/41 | 87%-100% | 1 | 41 | 3353 | 38 | obstacle_collision 1 |
| ours_lag | 41 | 31/41 | 61%-86% | 1 | 41 | 25132 | 127 | obstacle_collision 1, timeout_still_moving 9 |
| B2 | 41 | 5/41 | 5%-26% | 25 | - | 30526 | 61 | obstacle_collision 25, stuck_on_wall 10, timeout_still_moving 1 |
| b2_er | 41 | 3/41 | 3%-19% | 28 | - | 26443 | 90 | obstacle_collision 28, stuck_on_wall 10 |
| b2_stitch | 41 | 29/41 | 56%-82% | 8 | - | 29952 | 41 | obstacle_collision 8, stuck_on_wall 1, timeout_still_moving 3 |
| b2_stitch_cpu | 41 | 25/41 | 46%-74% | 11 | - | 27377 | 258 | obstacle_collision 11, stuck_on_wall 2, timeout_still_moving 3 |
| b2_stitch_nowall | 41 | 25/41 | 46%-74% | 9 | - | 23936 | 38 | obstacle_collision 9, stuck_on_wall 3, timeout_still_moving 4 |
| b2_stitch_nowall_cpu | 41 | 20/41 | 34%-64% | 12 | - | 23911 | 232 | obstacle_collision 12, stuck_on_wall 6, timeout_still_moving 3 |

- ours_lag vs b2_stitch (41 paired): only ours_lag 7 [6018, 6022, 6030, 6069, 6114, 6125, 7067], only b2_stitch 5 [6041, 6102, 6118, 7106, 7113]; exact McNemar p = 0.774
- astar_line_lag vs b2_stitch (41 paired): only astar_line_lag 11 [6018, 6022, 6030, 6056, 6069, 6085, 6114, 6122, 6124, 6125, 7067], only b2_stitch 0 []; exact McNemar p = 0.000977
- ours_lag vs b2_stitch_nowall (41 paired): only ours_lag 11 [6018, 6021, 6022, 6030, 6069, 6088, 6114, 6125, 7067, 7073, 7104], only b2_stitch_nowall 5 [6041, 6102, 6118, 7106, 7113]; exact McNemar p = 0.21
- astar_line_lag vs ours_lag (41 paired): only astar_line_lag 9 [6041, 6056, 6085, 6102, 6118, 6122, 6124, 7106, 7113], only ours_lag 0 []; exact McNemar p = 0.00391
- ours_lag vs B2 (41 paired): only ours_lag 26 [6011, 6021, 6022, 6023, 6030, 6043, 6044, 6062, 6069, 6070, 6076, 6088, 6114, 6123, 7000, 7011, 7018, 7035, 7038, 7067, 7073, 7081, 7089, 7091, 7104, 7109], only B2 0 []; exact McNemar p = 2.98e-08
- ours_lag vs b2_er (41 paired): only ours_lag 28 [6011, 6018, 6021, 6022, 6023, 6030, 6043, 6044, 6062, 6069, 6070, 6088, 6114, 6123, 6125, 7000, 7011, 7018, 7035, 7038, 7057, 7067, 7073, 7081, 7089, 7091, 7104, 7109], only b2_er 0 []; exact McNemar p = 7.45e-09
- b2_stitch_nowall_cpu vs b2_er (41 paired): only b2_stitch_nowall_cpu 17 [6011, 6041, 6043, 6056, 6062, 6102, 6118, 6123, 6125, 7000, 7018, 7035, 7038, 7057, 7081, 7091, 7113], only b2_er 0 []; exact McNemar p = 1.53e-05
- b2_stitch_nowall_cpu vs b2_stitch (41 paired): only b2_stitch_nowall_cpu 2 [6056, 6125], only b2_stitch 11 [6021, 6023, 6044, 6070, 6088, 7011, 7073, 7089, 7104, 7106, 7109]; exact McNemar p = 0.0225
- ours_lag vs b2_stitch_nowall_cpu (41 paired): only ours_lag 16 [6018, 6021, 6022, 6023, 6030, 6044, 6069, 6070, 6088, 6114, 7011, 7067, 7073, 7089, 7104, 7109], only b2_stitch_nowall_cpu 5 [6041, 6056, 6102, 6118, 7113]; exact McNemar p = 0.0266
- b2_stitch_nowall_cpu vs b2_stitch_nowall (41 paired): only b2_stitch_nowall_cpu 2 [6056, 6125], only b2_stitch_nowall 7 [6023, 6044, 6070, 7011, 7089, 7106, 7109]; exact McNemar p = 0.18
- ours_lag vs b2_stitch_cpu (41 paired): only ours_lag 11 [6018, 6022, 6030, 6044, 6069, 6070, 6088, 7011, 7067, 7089, 7109], only b2_stitch_cpu 5 [6041, 6056, 6102, 6118, 7113]; exact McNemar p = 0.21
- astar_line_lag vs b2_stitch_cpu (41 paired): only astar_line_lag 15 [6018, 6022, 6030, 6044, 6069, 6070, 6085, 6088, 6122, 6124, 7011, 7067, 7089, 7106, 7109], only b2_stitch_cpu 0 []; exact McNemar p = 6.1e-05
- b2_stitch_cpu vs b2_stitch (41 paired): only b2_stitch_cpu 3 [6056, 6114, 6125], only b2_stitch 7 [6044, 6070, 6088, 7011, 7089, 7106, 7109]; exact McNemar p = 0.344
- b2_stitch_cpu vs b2_stitch_nowall_cpu (41 paired): only b2_stitch_cpu 5 [6021, 6023, 6114, 7073, 7104], only b2_stitch_nowall_cpu 0 []; exact McNemar p = 0.0625
- gap closed by b2_stitch, B2 5 -> astar_line_lag 40 on 41: b2_stitch 29 (69% of the gap)
- gap closed by b2_stitch, B2 5 -> ours_lag 31 on 41: b2_stitch 29 (92% of the gap)

## beyond, route left 16-17: 23 scenarios

| method | finished | success | Wilson 95% CI | obstacle hit | used A* | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|---|---|
| astar_line_lag | 23 | 22/23 | 79%-99% | 1 | 23 | 3462 | 40 | obstacle_collision 1 |
| ours_lag | 23 | 20/23 | 68%-95% | 1 | 23 | 23140 | 122 | obstacle_collision 1, timeout_still_moving 2 |
| B2 | 23 | 5/23 | 10%-42% | 12 | - | 26435 | 52 | obstacle_collision 12, stuck_on_wall 6 |
| b2_er | 23 | 3/23 | 5%-32% | 14 | - | 24002 | 81 | obstacle_collision 14, stuck_on_wall 6 |
| b2_stitch | 23 | 16/23 | 49%-84% | 6 | - | 27482 | 38 | obstacle_collision 6, stuck_on_wall 1 |
| b2_stitch_cpu | 23 | 15/23 | 45%-81% | 7 | - | 24966 | 227 | obstacle_collision 7, timeout_still_moving 1 |
| b2_stitch_nowall | 23 | 12/23 | 33%-71% | 7 | - | 17633 | 30 | obstacle_collision 7, stuck_on_wall 3, timeout_still_moving 1 |
| b2_stitch_nowall_cpu | 23 | 11/23 | 29%-67% | 8 | - | 18787 | 192 | obstacle_collision 8, stuck_on_wall 4 |

- ours_lag vs b2_stitch (23 paired): only ours_lag 4 [6018, 6030, 6069, 6125], only b2_stitch 0 []; exact McNemar p = 0.125
- astar_line_lag vs b2_stitch (23 paired): only astar_line_lag 6 [6018, 6030, 6069, 6122, 6124, 6125], only b2_stitch 0 []; exact McNemar p = 0.0312
- ours_lag vs b2_stitch_nowall (23 paired): only ours_lag 8 [6018, 6021, 6030, 6069, 6088, 6125, 7073, 7104], only b2_stitch_nowall 0 []; exact McNemar p = 0.00781
- astar_line_lag vs ours_lag (23 paired): only astar_line_lag 2 [6122, 6124], only ours_lag 0 []; exact McNemar p = 0.5
- ours_lag vs B2 (23 paired): only ours_lag 15 [6021, 6023, 6030, 6043, 6069, 6070, 6076, 6088, 7000, 7018, 7035, 7073, 7081, 7091, 7104], only B2 0 []; exact McNemar p = 6.1e-05
- ours_lag vs b2_er (23 paired): only ours_lag 17 [6018, 6021, 6023, 6030, 6043, 6069, 6070, 6088, 6125, 7000, 7018, 7035, 7057, 7073, 7081, 7091, 7104], only b2_er 0 []; exact McNemar p = 1.53e-05
- b2_stitch_nowall_cpu vs b2_er (23 paired): only b2_stitch_nowall_cpu 8 [6043, 6125, 7000, 7018, 7035, 7057, 7081, 7091], only b2_er 0 []; exact McNemar p = 0.00781
- b2_stitch_nowall_cpu vs b2_stitch (23 paired): only b2_stitch_nowall_cpu 1 [6125], only b2_stitch 6 [6021, 6023, 6070, 6088, 7073, 7104]; exact McNemar p = 0.125
- ours_lag vs b2_stitch_nowall_cpu (23 paired): only ours_lag 9 [6018, 6021, 6023, 6030, 6069, 6070, 6088, 7073, 7104], only b2_stitch_nowall_cpu 0 []; exact McNemar p = 0.00391
- b2_stitch_nowall_cpu vs b2_stitch_nowall (23 paired): only b2_stitch_nowall_cpu 1 [6125], only b2_stitch_nowall 2 [6023, 6070]; exact McNemar p = 1
- ours_lag vs b2_stitch_cpu (23 paired): only ours_lag 5 [6018, 6030, 6069, 6070, 6088], only b2_stitch_cpu 0 []; exact McNemar p = 0.0625
- astar_line_lag vs b2_stitch_cpu (23 paired): only astar_line_lag 7 [6018, 6030, 6069, 6070, 6088, 6122, 6124], only b2_stitch_cpu 0 []; exact McNemar p = 0.0156
- b2_stitch_cpu vs b2_stitch (23 paired): only b2_stitch_cpu 1 [6125], only b2_stitch 2 [6070, 6088]; exact McNemar p = 1
- b2_stitch_cpu vs b2_stitch_nowall_cpu (23 paired): only b2_stitch_cpu 4 [6021, 6023, 7073, 7104], only b2_stitch_nowall_cpu 0 []; exact McNemar p = 0.125
- gap closed by b2_stitch, B2 5 -> astar_line_lag 22 on 23: b2_stitch 16 (65% of the gap)
- gap closed by b2_stitch, B2 5 -> ours_lag 20 on 23: b2_stitch 16 (73% of the gap)

## beyond, route left >= 18: 18 scenarios

| method | finished | success | Wilson 95% CI | obstacle hit | used A* | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|---|---|
| astar_line_lag | 18 | 18/18 | 82%-100% | 0 | 18 | 3214 | 35 |  |
| ours_lag | 18 | 11/18 | 39%-80% | 0 | 18 | 27676 | 134 | timeout_still_moving 7 |
| B2 | 18 | 0/18 | 0%-18% | 13 | - | 35755 | 73 | obstacle_collision 13, stuck_on_wall 4, timeout_still_moving 1 |
| b2_er | 18 | 0/18 | 0%-18% | 14 | - | 29562 | 101 | obstacle_collision 14, stuck_on_wall 4 |
| b2_stitch | 18 | 13/18 | 49%-88% | 2 | - | 33108 | 46 | obstacle_collision 2, timeout_still_moving 3 |
| b2_stitch_cpu | 18 | 10/18 | 34%-75% | 4 | - | 30458 | 297 | obstacle_collision 4, stuck_on_wall 2, timeout_still_moving 2 |
| b2_stitch_nowall | 18 | 13/18 | 49%-88% | 2 | - | 31989 | 47 | obstacle_collision 2, timeout_still_moving 3 |
| b2_stitch_nowall_cpu | 18 | 9/18 | 29%-71% | 4 | - | 30458 | 282 | obstacle_collision 4, stuck_on_wall 2, timeout_still_moving 3 |

- ours_lag vs b2_stitch (18 paired): only ours_lag 3 [6022, 6114, 7067], only b2_stitch 5 [6041, 6102, 6118, 7106, 7113]; exact McNemar p = 0.727
- astar_line_lag vs b2_stitch (18 paired): only astar_line_lag 5 [6022, 6056, 6085, 6114, 7067], only b2_stitch 0 []; exact McNemar p = 0.0625
- ours_lag vs b2_stitch_nowall (18 paired): only ours_lag 3 [6022, 6114, 7067], only b2_stitch_nowall 5 [6041, 6102, 6118, 7106, 7113]; exact McNemar p = 0.727
- astar_line_lag vs ours_lag (18 paired): only astar_line_lag 7 [6041, 6056, 6085, 6102, 6118, 7106, 7113], only ours_lag 0 []; exact McNemar p = 0.0156
- ours_lag vs B2 (18 paired): only ours_lag 11 [6011, 6022, 6044, 6062, 6114, 6123, 7011, 7038, 7067, 7089, 7109], only B2 0 []; exact McNemar p = 0.000977
- ours_lag vs b2_er (18 paired): only ours_lag 11 [6011, 6022, 6044, 6062, 6114, 6123, 7011, 7038, 7067, 7089, 7109], only b2_er 0 []; exact McNemar p = 0.000977
- b2_stitch_nowall_cpu vs b2_er (18 paired): only b2_stitch_nowall_cpu 9 [6011, 6041, 6056, 6062, 6102, 6118, 6123, 7038, 7113], only b2_er 0 []; exact McNemar p = 0.00391
- b2_stitch_nowall_cpu vs b2_stitch (18 paired): only b2_stitch_nowall_cpu 1 [6056], only b2_stitch 5 [6044, 7011, 7089, 7106, 7109]; exact McNemar p = 0.219
- ours_lag vs b2_stitch_nowall_cpu (18 paired): only ours_lag 7 [6022, 6044, 6114, 7011, 7067, 7089, 7109], only b2_stitch_nowall_cpu 5 [6041, 6056, 6102, 6118, 7113]; exact McNemar p = 0.774
- b2_stitch_nowall_cpu vs b2_stitch_nowall (18 paired): only b2_stitch_nowall_cpu 1 [6056], only b2_stitch_nowall 5 [6044, 7011, 7089, 7106, 7109]; exact McNemar p = 0.219
- ours_lag vs b2_stitch_cpu (18 paired): only ours_lag 6 [6022, 6044, 7011, 7067, 7089, 7109], only b2_stitch_cpu 5 [6041, 6056, 6102, 6118, 7113]; exact McNemar p = 1
- astar_line_lag vs b2_stitch_cpu (18 paired): only astar_line_lag 8 [6022, 6044, 6085, 7011, 7067, 7089, 7106, 7109], only b2_stitch_cpu 0 []; exact McNemar p = 0.00781
- b2_stitch_cpu vs b2_stitch (18 paired): only b2_stitch_cpu 2 [6056, 6114], only b2_stitch 5 [6044, 7011, 7089, 7106, 7109]; exact McNemar p = 0.453
- b2_stitch_cpu vs b2_stitch_nowall_cpu (18 paired): only b2_stitch_cpu 1 [6114], only b2_stitch_nowall_cpu 0 []; exact McNemar p = 1
- gap closed by b2_stitch, B2 0 -> astar_line_lag 18 on 18: b2_stitch 13 (72% of the gap)
- gap closed by b2_stitch, B2 0 -> ours_lag 11 on 18: b2_stitch 13 (118% of the gap)

## within budget (route left <= 15), all: 198 scenarios

| method | finished | success | Wilson 95% CI | obstacle hit | used A* | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|---|---|
| astar_line_lag | 198 | 197/198 | 97%-100% | 1 | 121 | 4042 | 45 | obstacle_collision 1 |
| ours_lag | 123 | 113/123 | 86%-96% | 1 | 86 | 14642 | 83 | obstacle_collision 1, timeout_still_moving 9 |
| B2 | 198 | 133/198 | 60%-73% | 51 | - | 13020 | 29 | obstacle_collision 51, stuck_on_wall 14 |
| b2_er | 198 | 153/198 | 71%-83% | 29 | - | 8360 | 31 | obstacle_collision 29, stuck_on_wall 15, timeout_still_moving 1 |
| b2_stitch | 198 | 163/198 | 76%-87% | 28 | - | 15878 | 31 | obstacle_collision 28, stuck_on_wall 6, timeout_still_moving 1 |
| b2_stitch_cpu | 123 | 95/123 | 69%-84% | 23 | - | 20504 | 207 | obstacle_collision 23, stuck_on_wall 4, timeout_still_moving 1 |
| b2_stitch_nowall_cpu | 123 | 91/123 | 66%-81% | 22 | - | 18322 | 190 | obstacle_collision 22, stuck_on_wall 6, timeout_still_moving 4 |

- ours_lag vs b2_stitch (123 paired): only ours_lag 23 [6002, 6009, 6012, 6016, 6031, 6036, 6039, 6054, 6055, 6061, 6079, 6084, 6091, 6116, 7012, 7039, 7042, 7056, 7065, 7076, 7085, 7115, 7116], only b2_stitch 5 [6010, 6080, 6087, 7061, 7103]; exact McNemar p = 0.000912
- astar_line_lag vs b2_stitch (198 paired): only astar_line_lag 34 [6002, 6009, 6012, 6016, 6031, 6036, 6039, 6051, 6054, 6055, 6061, 6079, 6084, 6091, 6095, 6100, 6108, 6109, 6116, 7010, 7012, 7031, 7039, 7042, 7056, 7065, 7076, 7083, 7085, 7090, 7115, 7116, 7118, 7127], only b2_stitch 0 []; exact McNemar p = 1.16e-10
- astar_line_lag vs ours_lag (123 paired): only astar_line_lag 10 [6010, 6080, 6087, 6109, 7010, 7031, 7061, 7090, 7103, 7127], only ours_lag 0 []; exact McNemar p = 0.00195
- ours_lag vs B2 (123 paired): only ours_lag 49 [6002, 6006, 6009, 6012, 6017, 6026, 6031, 6034, 6035, 6036, 6037, 6039, 6049, 6050, 6054, 6059, 6061, 6079, 6081, 6086, 6090, 6091, 6116, 6120, 6128, 7001, 7012, 7024, 7029, 7030, 7032, 7039, 7042, 7044, 7048, 7065, 7068, 7071, 7076, 7085, 7086, 7087, 7088, 7093, 7098, 7101, 7107, 7110, 7116], only B2 2 [6109, 7127]; exact McNemar p = 1.18e-12
- ours_lag vs b2_er (123 paired): only ours_lag 30 [6002, 6006, 6009, 6012, 6016, 6017, 6036, 6039, 6054, 6055, 6061, 6079, 6084, 6086, 6091, 6110, 6116, 7012, 7022, 7030, 7039, 7042, 7056, 7065, 7075, 7076, 7085, 7095, 7115, 7116], only b2_er 4 [6109, 7061, 7103, 7127]; exact McNemar p = 6.16e-06
- b2_stitch_nowall_cpu vs b2_er (123 paired): only b2_stitch_nowall_cpu 20 [6002, 6009, 6012, 6016, 6017, 6039, 6055, 6061, 6079, 6084, 6086, 6087, 6091, 6110, 7012, 7022, 7056, 7075, 7095, 7115], only b2_er 16 [6034, 6050, 6053, 6066, 6075, 6094, 6105, 6117, 7024, 7068, 7072, 7087, 7098, 7101, 7107, 7110]; exact McNemar p = 0.618
- b2_stitch_nowall_cpu vs b2_stitch (123 paired): only b2_stitch_nowall_cpu 16 [6002, 6009, 6012, 6016, 6031, 6039, 6055, 6061, 6079, 6084, 6091, 6109, 7012, 7056, 7115, 7127], only b2_stitch 20 [6006, 6010, 6034, 6050, 6053, 6066, 6075, 6080, 6094, 6105, 6117, 7024, 7030, 7068, 7072, 7087, 7098, 7101, 7107, 7110]; exact McNemar p = 0.618
- ours_lag vs b2_stitch_nowall_cpu (123 paired): only ours_lag 27 [6006, 6034, 6036, 6050, 6053, 6054, 6066, 6075, 6094, 6105, 6116, 6117, 7024, 7030, 7039, 7042, 7065, 7068, 7072, 7076, 7085, 7087, 7098, 7101, 7107, 7110, 7116], only b2_stitch_nowall_cpu 5 [6087, 6109, 7061, 7103, 7127]; exact McNemar p = 0.000113
- ours_lag vs b2_stitch_cpu (123 paired): only ours_lag 24 [6006, 6012, 6034, 6036, 6039, 6050, 6053, 6054, 6075, 6094, 6105, 6116, 7024, 7030, 7039, 7042, 7065, 7068, 7076, 7085, 7087, 7098, 7101, 7107], only b2_stitch_cpu 6 [6080, 6109, 7061, 7090, 7103, 7127]; exact McNemar p = 0.00143
- astar_line_lag vs b2_stitch_cpu (123 paired): only astar_line_lag 28 [6006, 6010, 6012, 6034, 6036, 6039, 6050, 6053, 6054, 6075, 6087, 6094, 6105, 6116, 7010, 7024, 7030, 7031, 7039, 7042, 7065, 7068, 7076, 7085, 7087, 7098, 7101, 7107], only b2_stitch_cpu 0 []; exact McNemar p = 7.45e-09
- b2_stitch_cpu vs b2_stitch (123 paired): only b2_stitch_cpu 16 [6002, 6009, 6016, 6031, 6055, 6061, 6079, 6084, 6091, 6109, 7012, 7056, 7090, 7115, 7116, 7127], only b2_stitch 16 [6006, 6010, 6034, 6050, 6053, 6075, 6087, 6094, 6105, 7024, 7030, 7068, 7087, 7098, 7101, 7107]; exact McNemar p = 1
- b2_stitch_cpu vs b2_stitch_nowall_cpu (123 paired): only b2_stitch_cpu 7 [6066, 6080, 6117, 7072, 7090, 7110, 7116], only b2_stitch_nowall_cpu 3 [6012, 6039, 6087]; exact McNemar p = 0.344
- gap closed by b2_stitch, B2 133 -> astar_line_lag 197 on 198: b2_stitch 163 (47% of the gap)
- gap closed by b2_stitch, B2 66 -> ours_lag 113 on 123: b2_stitch 95 (62% of the gap)

## within budget, longer detour: 123 scenarios

| method | finished | success | Wilson 95% CI | obstacle hit | used A* | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|---|---|
| astar_line_lag | 123 | 123/123 | 97%-100% | 0 | 86 | 4152 | 46 |  |
| ours_lag | 123 | 113/123 | 86%-96% | 1 | 86 | 14642 | 83 | obstacle_collision 1, timeout_still_moving 9 |
| B2 | 123 | 66/123 | 45%-62% | 44 | - | 16041 | 34 | obstacle_collision 44, stuck_on_wall 13 |
| b2_er | 123 | 87/123 | 62%-78% | 21 | - | 10917 | 39 | obstacle_collision 21, stuck_on_wall 14, timeout_still_moving 1 |
| b2_stitch | 123 | 95/123 | 69%-84% | 21 | - | 20781 | 39 | obstacle_collision 21, stuck_on_wall 6, timeout_still_moving 1 |
| b2_stitch_cpu | 123 | 95/123 | 69%-84% | 23 | - | 20504 | 207 | obstacle_collision 23, stuck_on_wall 4, timeout_still_moving 1 |
| b2_stitch_nowall_cpu | 123 | 91/123 | 66%-81% | 22 | - | 18322 | 190 | obstacle_collision 22, stuck_on_wall 6, timeout_still_moving 4 |

- ours_lag vs b2_stitch (123 paired): only ours_lag 23 [6002, 6009, 6012, 6016, 6031, 6036, 6039, 6054, 6055, 6061, 6079, 6084, 6091, 6116, 7012, 7039, 7042, 7056, 7065, 7076, 7085, 7115, 7116], only b2_stitch 5 [6010, 6080, 6087, 7061, 7103]; exact McNemar p = 0.000912
- astar_line_lag vs b2_stitch (123 paired): only astar_line_lag 28 [6002, 6009, 6012, 6016, 6031, 6036, 6039, 6054, 6055, 6061, 6079, 6084, 6091, 6109, 6116, 7010, 7012, 7031, 7039, 7042, 7056, 7065, 7076, 7085, 7090, 7115, 7116, 7127], only b2_stitch 0 []; exact McNemar p = 7.45e-09
- astar_line_lag vs ours_lag (123 paired): only astar_line_lag 10 [6010, 6080, 6087, 6109, 7010, 7031, 7061, 7090, 7103, 7127], only ours_lag 0 []; exact McNemar p = 0.00195
- ours_lag vs B2 (123 paired): only ours_lag 49 [6002, 6006, 6009, 6012, 6017, 6026, 6031, 6034, 6035, 6036, 6037, 6039, 6049, 6050, 6054, 6059, 6061, 6079, 6081, 6086, 6090, 6091, 6116, 6120, 6128, 7001, 7012, 7024, 7029, 7030, 7032, 7039, 7042, 7044, 7048, 7065, 7068, 7071, 7076, 7085, 7086, 7087, 7088, 7093, 7098, 7101, 7107, 7110, 7116], only B2 2 [6109, 7127]; exact McNemar p = 1.18e-12
- ours_lag vs b2_er (123 paired): only ours_lag 30 [6002, 6006, 6009, 6012, 6016, 6017, 6036, 6039, 6054, 6055, 6061, 6079, 6084, 6086, 6091, 6110, 6116, 7012, 7022, 7030, 7039, 7042, 7056, 7065, 7075, 7076, 7085, 7095, 7115, 7116], only b2_er 4 [6109, 7061, 7103, 7127]; exact McNemar p = 6.16e-06
- b2_stitch_nowall_cpu vs b2_er (123 paired): only b2_stitch_nowall_cpu 20 [6002, 6009, 6012, 6016, 6017, 6039, 6055, 6061, 6079, 6084, 6086, 6087, 6091, 6110, 7012, 7022, 7056, 7075, 7095, 7115], only b2_er 16 [6034, 6050, 6053, 6066, 6075, 6094, 6105, 6117, 7024, 7068, 7072, 7087, 7098, 7101, 7107, 7110]; exact McNemar p = 0.618
- b2_stitch_nowall_cpu vs b2_stitch (123 paired): only b2_stitch_nowall_cpu 16 [6002, 6009, 6012, 6016, 6031, 6039, 6055, 6061, 6079, 6084, 6091, 6109, 7012, 7056, 7115, 7127], only b2_stitch 20 [6006, 6010, 6034, 6050, 6053, 6066, 6075, 6080, 6094, 6105, 6117, 7024, 7030, 7068, 7072, 7087, 7098, 7101, 7107, 7110]; exact McNemar p = 0.618
- ours_lag vs b2_stitch_nowall_cpu (123 paired): only ours_lag 27 [6006, 6034, 6036, 6050, 6053, 6054, 6066, 6075, 6094, 6105, 6116, 6117, 7024, 7030, 7039, 7042, 7065, 7068, 7072, 7076, 7085, 7087, 7098, 7101, 7107, 7110, 7116], only b2_stitch_nowall_cpu 5 [6087, 6109, 7061, 7103, 7127]; exact McNemar p = 0.000113
- ours_lag vs b2_stitch_cpu (123 paired): only ours_lag 24 [6006, 6012, 6034, 6036, 6039, 6050, 6053, 6054, 6075, 6094, 6105, 6116, 7024, 7030, 7039, 7042, 7065, 7068, 7076, 7085, 7087, 7098, 7101, 7107], only b2_stitch_cpu 6 [6080, 6109, 7061, 7090, 7103, 7127]; exact McNemar p = 0.00143
- astar_line_lag vs b2_stitch_cpu (123 paired): only astar_line_lag 28 [6006, 6010, 6012, 6034, 6036, 6039, 6050, 6053, 6054, 6075, 6087, 6094, 6105, 6116, 7010, 7024, 7030, 7031, 7039, 7042, 7065, 7068, 7076, 7085, 7087, 7098, 7101, 7107], only b2_stitch_cpu 0 []; exact McNemar p = 7.45e-09
- b2_stitch_cpu vs b2_stitch (123 paired): only b2_stitch_cpu 16 [6002, 6009, 6016, 6031, 6055, 6061, 6079, 6084, 6091, 6109, 7012, 7056, 7090, 7115, 7116, 7127], only b2_stitch 16 [6006, 6010, 6034, 6050, 6053, 6075, 6087, 6094, 6105, 7024, 7030, 7068, 7087, 7098, 7101, 7107]; exact McNemar p = 1
- b2_stitch_cpu vs b2_stitch_nowall_cpu (123 paired): only b2_stitch_cpu 7 [6066, 6080, 6117, 7072, 7090, 7110, 7116], only b2_stitch_nowall_cpu 3 [6012, 6039, 6087]; exact McNemar p = 0.344
- gap closed by b2_stitch, B2 66 -> astar_line_lag 123 on 123: b2_stitch 95 (51% of the gap)
- gap closed by b2_stitch, B2 66 -> ours_lag 113 on 123: b2_stitch 95 (62% of the gap)

## within budget, equal length: 75 scenarios

| method | finished | success | Wilson 95% CI | obstacle hit | used A* | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|---|---|
| astar_line_lag | 75 | 74/75 | 93%-100% | 1 | 35 | 3860 | 44 | obstacle_collision 1 |
| B2 | 75 | 67/75 | 80%-94% | 7 | - | 8066 | 21 | obstacle_collision 7, stuck_on_wall 1 |
| b2_er | 75 | 66/75 | 79%-94% | 8 | - | 4166 | 18 | obstacle_collision 8, stuck_on_wall 1 |
| b2_stitch | 75 | 68/75 | 82%-95% | 7 | - | 7837 | 18 | obstacle_collision 7 |

- astar_line_lag vs b2_stitch (75 paired): only astar_line_lag 6 [6051, 6095, 6100, 6108, 7083, 7118], only b2_stitch 0 []; exact McNemar p = 0.0312
- gap closed by b2_stitch, B2 67 -> astar_line_lag 74 on 75: b2_stitch 68 (14% of the gap)

