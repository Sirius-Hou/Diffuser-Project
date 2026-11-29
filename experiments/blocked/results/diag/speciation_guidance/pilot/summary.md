# Speciation-window guidance: summary (PREREGISTRATION_ext.md section C) -- pilot

Guidance: obstacle cost on x0-hat (guide margin 0.15); x0 = push x0-hat only, xt0 = also shift x_t by gain * sqrt(alpha_bar_t) * the push. Window first:K = only the first K of 256 denoising steps. 64 samples per scenario, common random numbers across arms. "valid" = intact and clear (budget_sampling.score). P(>=1 valid) = 1 - (1 - q)^16 per scenario (guidance adds no network evaluations); "+ ER" applies early rejection at step 32 at the same NFE.

| group | arm | intact | clear | valid | split (clear, not intact) | via b | P(>=1 valid) | + ER | scenarios better / worse than none (valid count) |
|---|---|---|---|---|---|---|---|---|---|
| S-small | none | 66/96 | 30/96 | 19/96 (19.8%) | 11 | 66 | 0.76 | 0.95 | 0 / 0 |
| S-small | x0_first32 | 67/96 | 30/96 | 19/96 (19.8%) | 11 | 66 | 0.76 | 0.95 | 0 / 0 |
| S-small | xt0_first32_g1 | 67/96 | 32/96 | 20/96 (20.8%) | 12 | 64 | 0.84 | 0.99 | 1 / 0 |
| S-small | xt0_first32_g3 | 68/96 | 32/96 | 20/96 (20.8%) | 12 | 64 | 0.84 | 0.98 | 1 / 0 |
| S-small | xt0_first32_g10 | 68/96 | 38/96 | 24/96 (25.0%) | 14 | 58 | 0.97 | 0.99 | 2 / 1 |
| S-small | xt0_first64_g3 | 65/96 | 36/96 | 23/96 (24.0%) | 13 | 60 | 0.92 | 0.99 | 2 / 0 |
| S-small | xt0_all_g1 | 28/96 | 36/96 | 23/96 (24.0%) | 13 | 22 | 0.92 | 0.99 | 2 / 0 |
| S-small | xt0_first32_g30 | 68/96 | 41/96 | 25/96 (26.0%) | 16 | 53 | 0.97 | 0.99 | 2 / 0 |
| S-small | xt0_first32_g100 | 59/96 | 49/96 | 27/96 (28.1%) | 22 | 47 | 0.97 | 0.98 | 2 / 0 |
| S-small | xt0_first64_g30 | 60/96 | 60/96 | 32/96 (33.3%) | 28 | 34 | 0.98 | 0.99 | 3 / 0 |
| S-large | none | 64/96 | 33/96 | 23/96 (24.0%) | 10 | 60 | 0.89 | 0.99 | 0 / 0 |
| S-large | x0_first32 | 63/96 | 33/96 | 23/96 (24.0%) | 10 | 60 | 0.89 | 0.99 | 0 / 0 |
| S-large | xt0_first32_g1 | 65/96 | 34/96 | 25/96 (26.0%) | 9 | 60 | 0.94 | 0.99 | 1 / 0 |
| S-large | xt0_first32_g3 | 65/96 | 34/96 | 25/96 (26.0%) | 9 | 60 | 0.94 | 0.99 | 1 / 0 |
| S-large | xt0_first32_g10 | 65/96 | 34/96 | 25/96 (26.0%) | 9 | 60 | 0.92 | 0.98 | 2 / 0 |
| S-large | xt0_first64_g3 | 63/96 | 33/96 | 24/96 (25.0%) | 9 | 60 | 0.92 | 0.99 | 1 / 0 |
| S-large | xt0_all_g1 | 25/96 | 48/96 | 24/96 (25.0%) | 24 | 3 | 0.92 | 0.99 | 1 / 0 |
| S-large | xt0_first32_g30 | 65/96 | 38/96 | 27/96 (28.1%) | 11 | 55 | 0.94 | 0.97 | 2 / 0 |
| S-large | xt0_first32_g100 | 63/96 | 42/96 | 29/96 (30.2%) | 13 | 50 | 0.95 | 0.97 | 2 / 0 |
| S-large | xt0_first64_g30 | 58/96 | 47/96 | 29/96 (30.2%) | 18 | 46 | 0.95 | 0.97 | 2 / 0 |

