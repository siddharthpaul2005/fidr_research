# How to run everything yourself

The Python code runs in **WSL Ubuntu**, not in Windows Python, because Windows Python here has no numpy. Everything is already installed there:

- the virtual environment `~/fdir-venv` (numpy, scipy, matplotlib, unicorn, pymupdf, pypandoc);
- `arm-none-eabi-gcc`;
- the LaTeX compiler, at `~/tools/tectonic/tectonic`.

## 0. Open a shell in the repo

In PowerShell:

```powershell
wsl -d Ubuntu
```

Then inside Ubuntu:

```bash
cd /mnt/d/Dev/Projects/fidr_research
source ~/fdir-venv/bin/activate
```

All commands below are typed into that Ubuntu shell.

## 1. Quick check that the code runs (about 1 minute)

```bash
python paper_figures.py
```

Expected output:

```
fig1 written
fig2 written: onset 60 h, FDIR alarm +6.0 h, limit alarm +68.2 h
fig3 written
```

This writes the three figures of the paper into `paper/`:

| File | What it shows | Made from |
|---|---|---|
| `paper/fig1_pipeline.png` | Pipeline diagram (Fig. 1) | drawn in code |
| `paper/fig2_neutraliser.png` | Raw V_n vs fixed limit, and the FDIR residual, for one neutraliser-wear run (Fig. 2) | simulates the run fresh, using the thresholds in `results.json` and the limits in `extra_analyses.json` |
| `paper/fig3_ground.png` | Onboard vs ground-in-the-loop (Fig. 3) | `ground_vs_onboard.json`, `ground_vs_onboard_fast.json` |

The older README figures (`fig1_architecture.png` … `fig5_closedloop.png`) come from:

```bash
python figures.py
```

## 2. Compile the paper to PDF (about 10 s)

```bash
cd paper
~/tools/tectonic/tectonic -X compile napc2027_fdir_revised.tex
cd ..
```

This writes `paper/napc2027_fdir_revised.pdf` (7 pages). Some warnings about fonts and "Underfull \hbox" are normal; a warning containing "Overfull" or "error" is not.

To rebuild the Word version from the LaTeX:

```bash
cd paper && python make_docx.py && rm -f _pandoc_tmp.tex && cd ..
```

## 3. Re-run the experiments (check that the numbers reproduce)

Run them in this order. Each one writes a JSON file of results, which later steps read. To save the console output, add `| tee logs/<name>.txt` to a command.

| Command | Produces | Time |
|---|---|---|
| `python run_experiments.py` | `results.json`: thresholds, detection, false alarms, isolation, recovery, fixed point | ~7 min |
| `python sensitivity.py` | `sensitivity.json`: weak faults and thermal-model mismatch | ~6 min |
| `python extra_analyses.py` | `extra_analyses.json`: limit-check baseline, ablation, classifier weights | ~3 min |
| `python ground_vs_onboard.py` then `python ground_vs_onboard.py fast` | `ground_vs_onboard.json`, `ground_vs_onboard_fast.json` | ~3 min each |
| `python robustness.py` | `robustness.json`: correlated noise, glitches, step faults, growth rate (Table 6) | about 1 h or more (not logged) |
| `python extra_analyses3.py` | `extra_analyses3.json`: threshold bootstrap and calibration-size grid, classifier CV, window sweep, importance | ~6 min |
| `python closed_loop_multi.py` | `closed_loop_multi.json`: re-arm and repeated actions (Table 5) | ~21 min |
| `python sensitivity_noreg.py` | `sensitivity_noreg_check.json`: offset-only calibration | ~6 min |

**How to tell it worked.** `run_experiments.py` is deterministic, with fixed seeds. After running it, check:

```bash
git diff --stat results.json
```

Only the `runtime_s` line should change. Every threshold, detection rate and isolation number should be identical. (This was checked on 2026-12-23.)

## 4. The C code

```bash
cd c/variants
bash build_variants.sh      # ARM builds of full and no-BOCPD variants -> build_sizes.txt
bash emu_variants.sh        # instruction counts under emulation -> emu_counts_*.json
bash host_check.sh          # PC build: both variants give the same alarms/actions -> host_check.txt
python make_frames_closedloop.py && bash host_rearm_check.sh   # C re-arm vs Python -> host_rearm_check.txt
cd ../..
```

Expected results:
- `build_sizes.txt`: `fdir.o` is 3712 B for the full build and 2224 B without BOCPD.
- `host_check.txt`: identical lines for both builds.

All the numbers are summarised in `c/variants/RESULTS_A3.md`.

## If something fails

- **`ModuleNotFoundError: numpy`:** you're in Windows Python or forgot `source ~/fdir-venv/bin/activate`.
- **`FileNotFoundError: results.json`** (or another JSON): run the step that makes it first (table above).
- **Paths:** the repo is at `/mnt/d/Dev/Projects/fidr_research` inside Ubuntu.
