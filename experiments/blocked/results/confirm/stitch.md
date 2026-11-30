# Closed-loop window-stitched fallback (PREREGISTRATION_ext.md section E)

Paired scenarios with b2_stitch run: 239. b2_stitch = b2_er + 16 stitched plans of 576 steps when b2_er adopts an invalid plan with >= 576 steps left.

## beyond budget (route left >= 16), E1/E2: 41 scenarios

| method | success | Wilson 95% CI | obstacle hit | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|
| b2_stitch | 29/41 | 56%-82% | 8 | 29952 | 41 | obstacle_collision 8, stuck_on_wall 1, timeout_still_moving 3 |
| b2_stitch_nowall | 25/41 | 46%-74% | 9 | 23936 | 38 | obstacle_collision 9, stuck_on_wall 3, timeout_still_moving 4 |
| b2_er | 3/41 | 3%-19% | 28 | 26443 | 90 | obstacle_collision 28, stuck_on_wall 10 |
| B2 | 5/41 | 5%-26% | 25 | 30526 | 61 | obstacle_collision 25, stuck_on_wall 10, timeout_still_moving 1 |

b2_stitch vs b2_er: only b2_stitch 26 [6011, 6021, 6023, 6041, 6043, 6044, 6062, 6070, 6088, 6102, 6118, 6123, 7000, 7011, 7018, 7035, 7038, 7057, 7073, 7081, 7089, 7091, 7104, 7106, 7109, 7113], only b2_er 0 []; exact McNemar p = 2.98e-08.

b2_stitch vs B2: only b2_stitch 26 [6011, 6021, 6023, 6041, 6043, 6044, 6062, 6070, 6076, 6088, 6102, 6118, 6123, 7000, 7011, 7018, 7035, 7038, 7073, 7081, 7089, 7091, 7104, 7106, 7109, 7113], only B2 2 [6018, 6125]; exact McNemar p = 3.03e-06.

b2_stitch_nowall vs b2_er: only b2_stitch_nowall 22 [6011, 6023, 6041, 6043, 6044, 6062, 6070, 6102, 6118, 6123, 7000, 7011, 7018, 7035, 7038, 7057, 7081, 7089, 7091, 7106, 7109, 7113], only b2_er 0 []; exact McNemar p = 4.77e-07.

b2_stitch_nowall vs b2_stitch: only b2_stitch_nowall 0 [], only b2_stitch 4 [6021, 6088, 7073, 7104]; exact McNemar p = 0.125.

- b2_stitch_nowall: stitched draws in 35 episodes, adopted in 33, 25 of them succeed

- stitched draws: 101 in 40 episodes; draws with >= 1 valid plan 36 (mean valid share per draw 0.050); skipped for lack of steps 0
- stitched plan adopted in 36 episodes, 29 of them succeed; failures after adoption {'obstacle_collision': 4, 'stuck_on_wall': 0, 'timeout_still_moving': 3, 'stalled_off_goal': 0}
- no stitched plan adopted: 5 episodes, 5 identical to b2_er (success, steps, NFE without the stitched draws)

## beyond, route left 16-17: 23 scenarios

| method | success | Wilson 95% CI | obstacle hit | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|
| b2_stitch | 16/23 | 49%-84% | 6 | 27482 | 38 | obstacle_collision 6, stuck_on_wall 1 |
| b2_stitch_nowall | 12/23 | 33%-71% | 7 | 17633 | 30 | obstacle_collision 7, stuck_on_wall 3, timeout_still_moving 1 |
| b2_er | 3/23 | 5%-32% | 14 | 24002 | 81 | obstacle_collision 14, stuck_on_wall 6 |
| B2 | 5/23 | 10%-42% | 12 | 26435 | 52 | obstacle_collision 12, stuck_on_wall 6 |

b2_stitch vs b2_er: only b2_stitch 13 [6021, 6023, 6043, 6070, 6088, 7000, 7018, 7035, 7057, 7073, 7081, 7091, 7104], only b2_er 0 []; exact McNemar p = 0.000244.

b2_stitch vs B2: only b2_stitch 13 [6021, 6023, 6043, 6070, 6076, 6088, 7000, 7018, 7035, 7073, 7081, 7091, 7104], only B2 2 [6018, 6125]; exact McNemar p = 0.00739.

b2_stitch_nowall vs b2_er: only b2_stitch_nowall 9 [6023, 6043, 6070, 7000, 7018, 7035, 7057, 7081, 7091], only b2_er 0 []; exact McNemar p = 0.00391.

b2_stitch_nowall vs b2_stitch: only b2_stitch_nowall 0 [], only b2_stitch 4 [6021, 6088, 7073, 7104]; exact McNemar p = 0.125.

- b2_stitch_nowall: stitched draws in 18 episodes, adopted in 17, 12 of them succeed

- stitched draws: 52 in 22 episodes; draws with >= 1 valid plan 20 (mean valid share per draw 0.044); skipped for lack of steps 0
- stitched plan adopted in 20 episodes, 16 of them succeed; failures after adoption {'obstacle_collision': 4, 'stuck_on_wall': 0, 'timeout_still_moving': 0, 'stalled_off_goal': 0}
- no stitched plan adopted: 3 episodes, 3 identical to b2_er (success, steps, NFE without the stitched draws)

## beyond, route left 18-19: 13 scenarios

| method | success | Wilson 95% CI | obstacle hit | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|
| b2_stitch | 9/13 | 42%-87% | 2 | 24340 | 36 | obstacle_collision 2, timeout_still_moving 2 |
| b2_stitch_nowall | 9/13 | 42%-87% | 2 | 22791 | 37 | obstacle_collision 2, timeout_still_moving 2 |
| b2_er | 0/13 | 0%-23% | 9 | 25773 | 91 | obstacle_collision 9, stuck_on_wall 4 |
| B2 | 0/13 | 0%-23% | 9 | 33654 | 68 | obstacle_collision 9, stuck_on_wall 4 |

b2_stitch vs b2_er: only b2_stitch 9 [6011, 6041, 6118, 6123, 7011, 7038, 7089, 7106, 7109], only b2_er 0 []; exact McNemar p = 0.00391.

b2_stitch vs B2: only b2_stitch 9 [6011, 6041, 6118, 6123, 7011, 7038, 7089, 7106, 7109], only B2 0 []; exact McNemar p = 0.00391.

b2_stitch_nowall vs b2_er: only b2_stitch_nowall 9 [6011, 6041, 6118, 6123, 7011, 7038, 7089, 7106, 7109], only b2_er 0 []; exact McNemar p = 0.00391.

b2_stitch_nowall vs b2_stitch: only b2_stitch_nowall 0 [], only b2_stitch 0 []; exact McNemar p = 1.

- b2_stitch_nowall: stitched draws in 12 episodes, adopted in 11, 9 of them succeed

- stitched draws: 26 in 13 episodes; draws with >= 1 valid plan 11 (mean valid share per draw 0.089); skipped for lack of steps 0
- stitched plan adopted in 11 episodes, 9 of them succeed; failures after adoption {'obstacle_collision': 0, 'stuck_on_wall': 0, 'timeout_still_moving': 2, 'stalled_off_goal': 0}
- no stitched plan adopted: 2 episodes, 2 identical to b2_er (success, steps, NFE without the stitched draws)

## beyond, route left >= 20: 5 scenarios

| method | success | Wilson 95% CI | obstacle hit | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|
| b2_stitch | 4/5 | 38%-96% | 0 | 55906 | 71 | timeout_still_moving 1 |
| b2_stitch_nowall | 4/5 | 38%-96% | 0 | 55906 | 73 | timeout_still_moving 1 |
| b2_er | 0/5 | -0%-43% | 5 | 39413 | 128 | obstacle_collision 5 |
| B2 | 0/5 | -0%-43% | 4 | 41216 | 85 | obstacle_collision 4, timeout_still_moving 1 |

b2_stitch vs b2_er: only b2_stitch 4 [6044, 6062, 6102, 7113], only b2_er 0 []; exact McNemar p = 0.125.

b2_stitch vs B2: only b2_stitch 4 [6044, 6062, 6102, 7113], only B2 0 []; exact McNemar p = 0.125.

b2_stitch_nowall vs b2_er: only b2_stitch_nowall 4 [6044, 6062, 6102, 7113], only b2_er 0 []; exact McNemar p = 0.125.

b2_stitch_nowall vs b2_stitch: only b2_stitch_nowall 0 [], only b2_stitch 0 []; exact McNemar p = 1.

- b2_stitch_nowall: stitched draws in 5 episodes, adopted in 5, 4 of them succeed

- stitched draws: 23 in 5 episodes; draws with >= 1 valid plan 5 (mean valid share per draw 0.019); skipped for lack of steps 0
- stitched plan adopted in 5 episodes, 4 of them succeed; failures after adoption {'obstacle_collision': 0, 'stuck_on_wall': 0, 'timeout_still_moving': 1, 'stalled_off_goal': 0}
- no stitched plan adopted: 0 episodes, 0 identical to b2_er (success, steps, NFE without the stitched draws)

## within budget (route left <= 15), E3: 198 scenarios

| method | success | Wilson 95% CI | obstacle hit | mean NFE | mean planning time (s) | failures |
|---|---|---|---|---|---|---|
| b2_stitch | 163/198 | 76%-87% | 28 | 15878 | 31 | obstacle_collision 28, stuck_on_wall 6, timeout_still_moving 1 |
| b2_er | 153/198 | 71%-83% | 29 | 8360 | 31 | obstacle_collision 29, stuck_on_wall 15, timeout_still_moving 1 |
| B2 | 133/198 | 60%-73% | 51 | 13020 | 29 | obstacle_collision 51, stuck_on_wall 14 |

b2_stitch vs b2_er: only b2_stitch 13 [6006, 6010, 6017, 6080, 6086, 6087, 6110, 7022, 7030, 7033, 7063, 7075, 7095], only b2_er 3 [6031, 6109, 7127]; exact McNemar p = 0.0213.

b2_stitch vs B2: only b2_stitch 42 [6006, 6010, 6017, 6026, 6034, 6035, 6037, 6049, 6050, 6059, 6080, 6081, 6086, 6087, 6090, 6098, 6120, 6128, 7001, 7003, 7024, 7029, 7030, 7032, 7033, 7044, 7048, 7061, 7068, 7071, 7086, 7087, 7088, 7093, 7098, 7101, 7103, 7105, 7107, 7110, 7119, 7121], only B2 12 [6016, 6051, 6055, 6084, 6095, 6100, 6109, 7056, 7083, 7115, 7118, 7127]; exact McNemar p = 5.21e-05.

- stitched draws: 226 in 86 episodes; draws with >= 1 valid plan 50 (mean valid share per draw 0.036); skipped for lack of steps 26
- stitched plan adopted in 50 episodes, 43 of them succeed; failures after adoption {'obstacle_collision': 5, 'stuck_on_wall': 1, 'timeout_still_moving': 1, 'stalled_off_goal': 0}
- no stitched plan adopted: 148 episodes, 148 identical to b2_er (success, steps, NFE without the stitched draws)

Route left per scenario (beyond budget): 6011 18, 6018 16, 6021 16, 6022 18, 6023 16, 6030 16, 6041 18, 6043 16, 6044 20, 6056 19, 6062 21, 6063 17, 6069 17, 6070 16, 6076 16, 6085 22, 6088 16, 6102 21, 6114 19, 6118 18, 6119 16, 6122 16, 6123 18, 6124 17, 6125 17, 7000 17, 7011 19, 7018 16, 7035 17, 7038 18, 7057 17, 7067 19, 7073 16, 7081 16, 7089 19, 7091 16, 7099 16, 7104 17, 7106 18, 7109 18, 7113 22

