# Hand-over notes for Hardik: revised NAPC 2027 paper (ID 267)

## Files in `paper/`

| File | What it is |
|---|---|
| `napc2027_fdir_revised.tex` | Full revised paper in LaTeX, rebuilt from the submitted PDF with every fix applied. Compile with pdflatex, e.g. on Overleaf; upload the three figure files alongside it. |
| `napc2027_fdir_revised.docx` | The same paper converted to Word, for anyone who prefers editing in Word. Layout and equations need a check after conversion. |
| `fig1_pipeline.png`, `fig2_neutraliser.png`, `fig3_ground.png` | Figures 1–3, generated from the code by `paper_figures.py` in the repository root (300 dpi). Figure 1 now shows the recommended CUSUM AND Kalman setup and the safety and re-arm loop. |
| `response_to_reviewers.md` / `.docx` | Point-by-point response to Reviewers 2 and 3. One `[TO DO]` line on citations is left for you. |
| `make_docx.py` | Rebuilds the .docx from the .tex (run in the WSL venv). Edit the .tex, not the .docx, if you want both to stay in sync. |
| `fig_from_pdf/` | The raw extracted images; you can ignore this folder. |

## Please check or decide

1. **Author order.** The submitted full paper lists Siddharth first, while the original abstract listed Hardik first. The revised file keeps the full paper's order. Change it if CMT has it the other way.
2. **Title.** The title is set to match CMT exactly: "…for CubeSat-Class Ion Thruster's Health Monitoring".
3. **Citations to verify against the originals.** Reviewer 3 mentioned citation mismatches.
   - [1] Tsay et al.: is it SmallSat 2016 or the AIAA JPC 2016 iodine BIT-3 paper? Confirm the 1.1 mN and 1.28 kg figures.
   - [18] Anderson et al. 1999 (AIAA-99-2857): does it support "a more negative Va accelerates accelerator-grid erosion"?
   - [19] Anderson, Sengupta, Brophy 2004: check the "EBS unavoidable at full power after about 26,000 h" claim. Also check that it supports "operators made Va more negative as the grid wore" (used in Section 2.5).
   - [21] Wander & Förstner, IAC 2012: check the paper number.
   - Section 2.5 now cites [3, 11] for high-voltage conditioning as the standard remedy for recycles. Confirm, or add a better reference.
4. **Physics wording.** Please read Sections 2.3 (fault provenance), 2.5 (physical basis of the actions) and 3.4 (repeated actions) as the propulsion person. Those are the parts the reviewers questioned.
5. **Page limit.** The revision adds about one page: Tables 5 and 6 and Section 3.7. Trim if NAPC has a page limit.

## What changed

The details are in `response_to_reviewers.md`.

- Reframed as a simulation and embedded feasibility study. There is no claim of real-data validation or measured hardware.
- New fusion study: CUSUM AND Kalman is recommended, and BOCPD is optional.
- New robustness study: correlated noise, glitches, step faults, growth rate.
- Threshold study: bootstrap, plus 25/50/100 calibration runs × margins.
- Classifier details: cross-validation, window sweep, permutation importance, signature check.
- Re-arming is implemented in the C and Python code, and repeated actions are studied under the safety rules.
- Footprint of both variants is measured with the same toolchain (Table 5). The numbers changed slightly from the submitted paper because the code now includes re-arming and the toolchain was rebuilt.
- Number fixes:
  - "up to nine times" (vote without CUSUM or Kalman) is now "4.6 to 10.7 times";
  - "optimally tuned" is now "tightly tuned";
  - BOCPD float32 error is 9.3e-5;
  - the 69 % expf share includes its helpers;
  - fixed-point alarm times are identical in 596 of 600 runs, not "unchanged".

All numbers in the paper come from result files in the repository (`results.json`, `robustness.json`, `extra_analyses3.json`, `closed_loop_multi.json`, `c/variants/*`) and the logs in `logs/`.

## Not yet checked (be aware)

- **The .tex has not been compiled.** There is no LaTeX on Siddharth's PC. It passed a structural check (balanced braces and environments, cell counts in every table row). Compile it once on Overleaf and look at the wide tables (2, 3, 6), which are close to the page width.
- **The .docx layout has not been viewed.** It was converted with pandoc and is single-column. Equations are Word equations. Check it before submitting if Word is the format NAPC wants.
- **The offset-only calibration result** (Section 3.5) was recreated with `sensitivity_noreg.py`. The original script was lost. At 1.5× thermal mismatch the recreated run gives false alarms in 100 of 100 runs, where the old file says 74. The paper now uses the reproducible number.
- **The C re-arm check:** in 4 of 20 closed-loop runs, the C code picks a different (neighbouring) class than Python at one post-re-arm decision. The cause is fixed-point vs float near a class boundary. The paper says so.
