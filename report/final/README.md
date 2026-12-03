# Final paper (IEEE conference format, 6 pages)

| File | Content |
|---|---|
| `en/main.tex`, `en/main.pdf` | The paper, English |
| `zh/main.tex`, `zh/main.pdf` | Simplified Chinese translation of the same text, paragraph by paragraph, for review |
| `SOURCES.md` | Where every number in the paper comes from |

Built on `report/en/main.tex` (Alec's draft): same figures, number macros (`report/figures/numbers.tex`), algorithms,
proposition and references. Story: a small, unforeseen map change (one blocked cell) with model and map otherwise
fixed; detect earlier, choose a feasible corridor, spend less compute.

Changes with respect to `report/en/main.tex`:

1. Title and introduction follow the proposal title and the research question (no "When does it need A*?").
2. Table I adds the two reruns with new sampling noise (`experiments/verification/`); the text reports that the
   pre-registered criterion was not met (junctions vs. B2: 9 vs. 2, p = 0.065 twice) and that corners stay significant.
3. The closed-loop budget evidence uses only the longer-detour scenarios: 8/17 vs. 1/11, p = 0.049 (was 24/34 vs. 1/12).
4. Hard limit: location control P1 (`experiments/ken_diagnostics/`) and the warm-start test P2 ("hard to sample, not
   impossible to draw"; valid 384-step plans rarely execute). "About 16 cells" is replaced by the measured 14-15 cells.
5. Early rejection and window stitching share one closed-loop table (Table III, NFE included); the post hoc split of
   the confirmatory test by detour type is reported; the within-budget gain of B2-stitch is marked as using walls.
6. The confirmatory test is described once as 240 scenarios (two batches of 120); the setup no longer says 120.
7. B0 without obstacle is described with the corrected failure cause (missed turns, `sirius/b0-correction`).
8. The budget law is text only (its figure was dropped to fit 6 pages); the acknowledgment was removed.

Compile: `tectonic main.tex` in `en/` or `zh/` (Tectonic 0.17, used for the committed PDFs), or `xelatex main.tex`.
`en/` switches to Times-like fonts only under XeTeX, so pdflatex (Overleaf) should also work; not tested here. The
Chinese version uses the Fandol fonts that ship with TeX Live and Tectonic.
