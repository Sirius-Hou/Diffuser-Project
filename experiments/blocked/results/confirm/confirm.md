# Confirmatory test of early rejection (PREREGISTRATION_ext.md section B, Amendment 1)

Paired scenarios: 240 confirm 120, confirm2 120 (excluded: 0 []; no route left: [7043]).
Primary test: within budget, pooled over both batches.

## pooled, within budget (route left <= 15): 198 scenarios

- b2_er 153/198 (71%-83%), B2 133/198 (60%-73%)
- discordant: only b2_er 35 [6026, 6031, 6034, 6035, 6037, 6049, 6050, 6059, 6081, 6090, 6098, 6120, 6128, 7001, 7003, 7024, 7029, 7032, 7044, 7048, 7061, 7068, 7071, 7086, 7087, 7088, 7093, 7098, 7101, 7103, 7105, 7107, 7110, 7119, 7121], only B2 15 [6016, 6051, 6055, 6084, 6095, 6100, 6110, 7022, 7056, 7063, 7075, 7083, 7095, 7115, 7118]; exact McNemar p = 0.0066
- obstacle collisions: b2_er 29, B2 51; mean NFE per episode: b2_er 8360, B2 13020
- failures b2_er {'obstacle_collision': 29, 'stuck_on_wall': 15, 'timeout_still_moving': 1, 'stalled_off_goal': 0}; B2 {'obstacle_collision': 51, 'stuck_on_wall': 14, 'timeout_still_moving': 0, 'stalled_off_goal': 0}

## pooled, beyond budget (route left >= 16): 41 scenarios

- b2_er 3/41 (3%-19%), B2 5/41 (5%-26%)
- discordant: only b2_er 1 [6076], only B2 3 [6018, 6125, 7057]; exact McNemar p = 0.625
- obstacle collisions: b2_er 28, B2 25; mean NFE per episode: b2_er 26443, B2 30526
- failures b2_er {'obstacle_collision': 28, 'stuck_on_wall': 10, 'timeout_still_moving': 0, 'stalled_off_goal': 0}; B2 {'obstacle_collision': 25, 'stuck_on_wall': 10, 'timeout_still_moving': 1, 'stalled_off_goal': 0}

## confirm, within budget (route left <= 15): 95 scenarios

- b2_er 71/95 (65%-82%), B2 65/95 (59%-77%)
- discordant: only b2_er 13 [6026, 6031, 6034, 6035, 6037, 6049, 6050, 6059, 6081, 6090, 6098, 6120, 6128], only B2 7 [6016, 6051, 6055, 6084, 6095, 6100, 6110]; exact McNemar p = 0.263
- obstacle collisions: b2_er 16, B2 21; mean NFE per episode: b2_er 8784, B2 13277
- failures b2_er {'obstacle_collision': 16, 'stuck_on_wall': 8, 'timeout_still_moving': 0, 'stalled_off_goal': 0}; B2 {'obstacle_collision': 21, 'stuck_on_wall': 9, 'timeout_still_moving': 0, 'stalled_off_goal': 0}

## confirm, beyond budget (route left >= 16): 25 scenarios

- b2_er 3/25 (4%-30%), B2 4/25 (6%-35%)
- discordant: only b2_er 1 [6076], only B2 2 [6018, 6125]; exact McNemar p = 1
- obstacle collisions: b2_er 14, B2 11; mean NFE per episode: b2_er 23400, B2 29092
- failures b2_er {'obstacle_collision': 14, 'stuck_on_wall': 8, 'timeout_still_moving': 0, 'stalled_off_goal': 0}; B2 {'obstacle_collision': 11, 'stuck_on_wall': 9, 'timeout_still_moving': 1, 'stalled_off_goal': 0}

## confirm2, within budget (route left <= 15): 103 scenarios

- b2_er 82/103 (71%-86%), B2 68/103 (56%-74%)
- discordant: only b2_er 22 [7001, 7003, 7024, 7029, 7032, 7044, 7048, 7061, 7068, 7071, 7086, 7087, 7088, 7093, 7098, 7101, 7103, 7105, 7107, 7110, 7119, 7121], only B2 8 [7022, 7056, 7063, 7075, 7083, 7095, 7115, 7118]; exact McNemar p = 0.0161
- obstacle collisions: b2_er 13, B2 30; mean NFE per episode: b2_er 7968, B2 12783
- failures b2_er {'obstacle_collision': 13, 'stuck_on_wall': 7, 'timeout_still_moving': 1, 'stalled_off_goal': 0}; B2 {'obstacle_collision': 30, 'stuck_on_wall': 5, 'timeout_still_moving': 0, 'stalled_off_goal': 0}

## confirm2, beyond budget (route left >= 16): 16 scenarios

- b2_er 0/16 (0%-19%), B2 1/16 (1%-28%)
- discordant: only b2_er 0 [], only B2 1 [7057]; exact McNemar p = 1
- obstacle collisions: b2_er 14, B2 14; mean NFE per episode: b2_er 31198, B2 32768
- failures b2_er {'obstacle_collision': 14, 'stuck_on_wall': 2, 'timeout_still_moving': 0, 'stalled_off_goal': 0}; B2 {'obstacle_collision': 14, 'stuck_on_wall': 1, 'timeout_still_moving': 0, 'stalled_off_goal': 0}

