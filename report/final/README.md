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
6. Not used from the deck: "short legs: 98%" (no source found in the results); the paper reports the measured 0/832
   for one long plan with interior pins instead.

Compile: `xelatex main.tex` twice in `en/` or `zh/` (TeX Live 2024 XeLaTeX, used for the PDFs on `alec/paper`), or `tectonic main.tex`.
`en/` switches to Times-like fonts only under XeTeX, so pdflatex (Overleaf) should also work; not tested here. The
Chinese version uses the Fandol fonts that ship with TeX Live and Tectonic.
