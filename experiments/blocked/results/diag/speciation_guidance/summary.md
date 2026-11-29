# Speciation-window guidance: summary (PREREGISTRATION_ext.md section C)

Guidance: obstacle cost on x0-hat (guide margin 0.15); x0 = push x0-hat only, xt0 = also shift x_t by gain * sqrt(alpha_bar_t) * the push. Window first:K = only the first K of 256 denoising steps. 64 samples per scenario, common random numbers across arms. "valid" = intact and clear (budget_sampling.score). P(>=1 valid) = 1 - (1 - q)^16 per scenario (guidance adds no network evaluations); "+ ER" applies early rejection at step 32 at the same NFE.

| group | arm | intact | clear | valid | split (clear, not intact) | via b | P(>=1 valid) | + ER | scenarios better / worse than none (valid count) |
|---|---|---|---|---|---|---|---|---|---|
| S-small | none | 675/768 | 279/768 | 232/768 (30.2%) | 47 | 482 | 0.69 | 0.80 | 0 / 0 |
| S-small | xt0_first64_g30 | 581/768 | 390/768 | 291/768 (37.9%) | 99 | 367 | 0.81 | 0.82 | 9 / 1 |
| S-small | xt0_first32_g30 | 630/768 | 343/768 | 273/768 (35.5%) | 70 | 418 | 0.75 | 0.81 | 7 / 1 |
| S-small | xt0_mid_g30 | 626/768 | 309/768 | 246/768 (32.0%) | 63 | 451 | 0.73 | 0.80 | 7 / 0 |
| S-small | xt0_all_g30 | 356/768 | 653/768 | 343/768 (44.7%) | 310 | 0 | 0.89 | 0.83 | 10 / 1 |
| S-large | none | 625/768 | 152/768 | 133/768 (17.3%) | 19 | 608 | 0.58 | 0.78 | 0 / 0 |
| S-large | xt0_first64_g30 | 530/768 | 247/768 | 189/768 (24.6%) | 58 | 508 | 0.74 | 0.74 | 9 / 0 |
| S-large | xt0_first32_g30 | 581/768 | 198/768 | 163/768 (21.2%) | 35 | 560 | 0.67 | 0.73 | 8 / 1 |
| S-large | xt0_mid_g30 | 552/768 | 176/768 | 135/768 (17.6%) | 41 | 575 | 0.60 | 0.78 | 2 / 0 |
| S-large | xt0_all_g30 | 209/768 | 589/768 | 203/768 (26.4%) | 386 | 11 | 0.82 | 0.80 | 11 / 0 |
| L-small | none | 701/768 | 19/768 | 0/768 (0.0%) | 19 | 748 | 0.00 | 0.00 | 0 / 0 |
| L-small | xt0_first64_g30 | 562/768 | 40/768 | 0/768 (0.0%) | 40 | 726 | 0.00 | 0.00 | 0 / 0 |
| L-small | xt0_first32_g30 | 684/768 | 19/768 | 0/768 (0.0%) | 19 | 748 | 0.00 | 0.00 | 0 / 0 |
| L-small | xt0_mid_g30 | 661/768 | 23/768 | 0/768 (0.0%) | 23 | 741 | 0.00 | 0.00 | 0 / 0 |
| L-small | xt0_all_g30 | 22/768 | 411/768 | 12/768 (1.6%) | 399 | 0 | 0.08 | 0.08 | 1 / 0 |
| L-large | none | 356/384 | 0/384 | 0/384 (0.0%) | 0 | 384 | 0.00 | 0.00 | 0 / 0 |
| L-large | xt0_first64_g30 | 329/384 | 3/384 | 0/384 (0.0%) | 3 | 379 | 0.00 | 0.00 | 0 / 0 |
| L-large | xt0_first32_g30 | 355/384 | 0/384 | 0/384 (0.0%) | 0 | 384 | 0.00 | 0.00 | 0 / 0 |
| L-large | xt0_mid_g30 | 340/384 | 1/384 | 0/384 (0.0%) | 1 | 382 | 0.00 | 0.00 | 0 / 0 |
| L-large | xt0_all_g30 | 0/384 | 207/384 | 0/384 (0.0%) | 207 | 0 | 0.00 | 0.00 | 0 / 0 |

## Pre-registered checks (S = within budget, 24 scenarios; L = beyond, 18)

- C1 timing: xt0_first64_g30 vs the same gain after commitment / at every step, S pooled valid: 480 vs xt0_mid_g30 381, xt0_all_g30 546 (pass if >= 1.25x both) -> FAIL
- C2 guidance helps: xt0_first64_g30 vs none, S pooled 480 vs 365; scenarios better 18, worse 1, exact sign p = 7.63e-05 (pass if >= 1.25x and better > worse) -> PASS
- C3 hard limit: L pooled valid share per arm none 0.0%, xt0_first64_g30 0.0%, xt0_first32_g30 0.0%, xt0_mid_g30 0.0%, xt0_all_g30 1.0% (pass if every arm <= 2%) -> PASS

