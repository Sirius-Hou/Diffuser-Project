# Window-stitched long plans: summary (PREREGISTRATION_ext.md section D)

## Pilot: no obstacle (intact share; median plan arc length)

| BFS distance | plain384 | stitch576_x0 | stitch576_none | stitch768_x0 | stitch768_none |
|---|---|---|---|---|---|
| 12 | 0.99 (15.4) | 0.87 (23.0) | 0.48 (23.2) | 0.78 (30.9) | 0.30 (30.7) |
| 16 | 0.64 (17.4) | 0.94 (22.8) | 0.53 (23.4) | 0.80 (30.2) | 0.28 (31.1) |
| 18 | 0.62 (18.4) | 1.00 (22.8) | 0.52 (23.8) | 0.89 (30.8) | 0.39 (31.2) |
| 20 | - | - | - | - | - |
| 22 | - | - | - | - | - |
| 24 | - | - | - | - | - |

Rule (pre-registered): boundary with the higher intact share for stitched 768 at d >= 18: x0 0.891, none 0.391 -> **x0**

## Test `test_x0`

| group | arm | scenarios | intact | clear | valid | scenarios with >= 1 valid | median arc | P(>=1 valid), same NFE as best-of-16 | + early rejection |
|---|---|---|---|---|---|---|---|---|---|
| S-small | plain384 | 12 | 667/768 | 283/768 | 248/768 (32.3%) | 10/12 | 15.6 | 0.69 | 0.65 |
| S-small | plain768 | 12 | 136/768 | 158/768 | 21/768 (2.7%) | 8/12 | 30.7 | 0.18 | 0.15 |
| S-small | stitch576 | 12 | 664/768 | 196/768 | 148/768 (19.3%) | 7/12 | 22.8 | 0.43 | 0.45 |
| S-small | stitch768 | 12 | 616/768 | 159/768 | 119/768 (15.5%) | 8/12 | 30.6 | 0.38 | 0.41 |
| S-large | plain384 | 12 | 641/768 | 156/768 | 144/768 (18.8%) | 10/12 | 15.7 | 0.63 | 0.81 |
| S-large | plain768 | 12 | 138/768 | 84/768 | 5/768 (0.7%) | 2/12 | 30.7 | 0.05 | 0.05 |
| S-large | stitch576 | 12 | 594/768 | 150/768 | 106/768 (13.8%) | 12/12 | 23.6 | 0.49 | 0.64 |
| S-large | stitch768 | 12 | 564/768 | 96/768 | 68/768 (8.9%) | 11/12 | 31.3 | 0.31 | 0.59 |
| L-small | plain384 | 12 | 724/768 | 16/768 | 0/768 (0.0%) | 0/12 | 15.8 | 0.00 | 0.00 |
| L-small | plain768 | 12 | 156/768 | 14/768 | 1/768 (0.1%) | 1/12 | 30.8 | 0.01 | 0.00 |
| L-small | stitch576 | 12 | 702/768 | 37/768 | 35/768 (4.6%) | 9/12 | 22.7 | 0.29 | 0.45 |
| L-small | stitch768 | 12 | 634/768 | 66/768 | 54/768 (7.0%) | 11/12 | 30.5 | 0.30 | 0.61 |
| L-large | plain384 | 6 | 352/384 | 0/384 | 0/384 (0.0%) | 0/6 | 15.1 | 0.00 | 0.00 |
| L-large | plain768 | 6 | 124/384 | 1/384 | 0/384 (0.0%) | 0/6 | 29.9 | 0.00 | 0.00 |
| L-large | stitch576 | 6 | 341/384 | 27/384 | 21/384 (5.5%) | 4/6 | 22.7 | 0.30 | 0.39 |
| L-large | stitch768 | 6 | 328/384 | 49/384 | 35/384 (9.1%) | 6/6 | 30.7 | 0.38 | 0.64 |

Checks (L groups, 18 scenarios):
- D1: stitched 768 has >= 1 valid plan in 17/18 scenarios (pass if >= 9); pooled valid 7.7% (pass if >= 5%) -> PASS
- D2: stitched 768 vs one-piece 768, valid per scenario: better 17, worse 0, exact sign p = 1.53e-05; pooled 89 vs 1 (pass if >= 2x and better > worse) -> PASS
- plain 384: >= 1 valid in 0/18, pooled 0


