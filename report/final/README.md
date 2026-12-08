# Final paper (IEEE conference format, 6 pages)

| File | Content |
|---|---|
| `en/main.tex`, `en/main.pdf` | The paper, English |
| `zh/main.tex`, `zh/main.pdf` | Simplified Chinese translation of the same text, paragraph by paragraph, for review |
| `SOURCES.md` | Where every number in the paper comes from |

Version on branch `alec/paper` (2026-12-06): title, storyline and headline numbers follow the presentation
`report/Diffuser_Rerouting_Waterloo_EN.pdf` (Dec 4); the format stays IEEE conference (two columns, 6 pages) with
the sections abstract; introduction and related work; methodology; experimental setup; results and discussion;
conclusion. Both `en/` and `zh/` were rewritten; `zh/` is still a paragraph-by-paragraph translation of `en/`.

Storyline (as in the deck): an unseen obstacle appears after the plan is sampled -> replanning alone fails most
detours (B0/B1/B2) -> two limits of the frozen model (too long: ~14 cells per plan; wrong corridor: fixed by
denoising step 32) -> three map-free fixes (window stitching, discard at step 32, early push) help but none picks the
corridor -> A* picks the corridor and the frozen Diffuser draws the legs (34% -> 79-86%) -> "the motion holds, the
route needs help".

Changes with respect to the 2026-12-03 version (`sirius/paper`, commit 1df3743):

1. Title without subtitle, as on the deck. Sections merged to the six required ones.
2. Introduction motivated as on the deck (blocked road, slipping object); research question and objectives quoted
   from the deck. Related work adds NoMaD and HDP (route/motion split with retraining), from the deck's backup slide.
3. Results reordered as the deck: baselines -> two limits -> three fixes -> A*. Table III is the deck's closed-loop
   ladder on the 123 within-budget scenarios that need a detour and the 41 beyond the budget, with ours (deck p. 19);
   the device of every row is marked and only same-device pairs are tested.
4. Removed: A*-line and the oracle (team decision of 12-02 not to report A*-line), the "learned legs" subsection,
   partial blockage, and the guidance-channel table. The guidance result stays as Fix 3 (offline only).
5. Added: the pipeline figure (`experiments/blocked/figures/fig_pipeline.pdf`) and the closed-loop stitching
   example (`experiments/blocked/results/diag/stitch/fig_closed_loop_wide.png`).
6. "Short legs: 98%" (deck p. 16) is in the paper since branch `alec/paper-polish` (2026-12-06), next to the measured
   0/832 for one long plan with interior pins; source in `SOURCES.md`.

Checked against the deck on `alec/paper-polish` (2026-12-06): the paper follows the deck wherever they overlap. Fixed
there: contribution (1) now says replanning alone completes at most 14 of 29 (B1 reaches 48%, not 34%); the early push
is written as on deck p. 12, x_t <- x_t + g sqrt(alpha_bar_t) Delta; the limit tests hold the ball at the centre of a
start cell (deck p. 10 "ball held at the start", as in `diag/budget_law.py` and `diag/early_reject.py`); "or gets
bumped" (p. 3) and "longer episodes" (p. 23) added. Kept on purpose where the deck is loose or inconsistent: 123
within-budget detour scenarios (p. 19; pp. 10, 12, 13 say 124/165 from an older split, same percentages); "valid"
instead of the deck's "avoid" for 18-30% and 14 of 64 (these count valid plans; 29 of the 64 avoid the cell).
`zh/` has the same fixes, plus one translation error corrected: the Fig. 2 caption said the A* route is 12 cells
long; it is 12 cells longer than the blocked route (deck p. 6: 9 -> 21 cells). All numbers in `zh/` were compared
paragraph by paragraph with `en/` and match.

Strengthened for the five grading criteria on `alec/paper-polish` (2026-12-07), still 6 pages, nothing the deck
says was changed (only additions, and a few repeated sentences cut to make room):

| Criterion | What was added |
|---|---|
| Technical depth (30%) | Eq. (1), q = sum over corridors avoiding o of pi(h) nu(h), in Sec. II "Two limits"; each method is mapped to the factor it changes. Prop. 1 is checked with the measured r, rho, c at step 32 (rho/c = 1.9 and 2.5 within the budget). |
| Experimental validation (25%) | B2 failure modes (13 hits, 6 stuck) and the closed-loop split by route left (8/17 vs 1/11, Fisher p = 0.049); ours (corner) failure modes (3 timeouts, 1 stuck, recovered by the lag trigger: 26/29); pre-registered success-radius check (0.75 and 1.0); junction legs whose shortest corridor is blocked: 8/488 samples clear vs 96% when open. |
| Originality / insight (15%) | Contributions name what is new (budget predicted from training data alone; a closed-form pay-off condition for early rejection); conclusion: both limits can be measured before deployment. |
| Relevance to robot learning (10%) | Intro: the deployment problem of frozen generative planners and policies; Discussion: the two limits applied to diffusion policies over action chunks (new reference: Chi et al., RSS 2023, checked on Crossref and doi.org). |
| Clarity (20%) | Each contribution points to its section; Table II caption shortened; repeated sentences removed. |

To fit 6 pages: Fig. 4 is 0.70 instead of 0.86 text width; the Biroli reference uses its article number (9957,
from Crossref) instead of the DOI text (the title still links to the DOI). In `zh/` the Table II caption is a little
shorter than a literal translation, which removes a 5-line gap at the bottom of page 4.

Compile: `xelatex main.tex` twice in `en/` or `zh/` (TeX Live 2024 XeLaTeX, used for the PDFs on `alec/paper`), or `tectonic main.tex`.
`en/` switches to Times-like fonts only under XeTeX, so pdflatex (Overleaf) should also work; not tested here. The
Chinese version uses the Fandol fonts that ship with TeX Live and Tectonic.
