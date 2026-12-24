# Response to reviewers – NAPC 2027, Paper ID 267

**Onboard Autonomous Fault Detection, Isolation, and Recovery for CubeSat-Class Ion Thruster's Health Monitoring**
Siddharth Paul, Hardik Gangrade

We thank both reviewers. Every point raised led to a change in the paper, the code, or both. All new results come from scripts added to the public repository, and their console logs are in `logs/16`–`19`. Section numbers refer to the revised paper.

---

## Reviewer #2

**2.1 – Fault severity ranges: traceable to NSTAR/NEXT or illustrative? Sensitivity to ramp rate and noise colour.**
The ranges are illustrative. Section 2.3 now has a "Provenance of the fault ranges" paragraph. It says the *direction* of each signature follows the documented NSTAR/NEXT wear mechanisms, while the *magnitudes and growth times* are our assumptions, chosen so that every fault becomes clearly abnormal within a 300 h run. Wear is therefore strongly time-compressed relative to the life tests. New robustness runs (Table 6, Section 3.5) cover:
- growth time ×0.25 and ×4 (delays scale roughly in proportion, everything still detected);
- abrupt step faults at 10 % and 25 % severity (detected within 0.2–1.0 h);
- AR(1)-correlated sensor noise with ρ = 0.5, 0.8, 0.95;
- one-frame ±8σ telemetry glitches.

The correlated-noise result is the most important one. Thresholds derived from white-noise healthy runs do not transfer: almost every run gives a false alarm at ρ ≥ 0.5. With thresholds re-derived from correlated healthy runs, CUSUM, Kalman and CUSUM-and-Kalman recover (0–3 false alarms) at longer delays. We now state explicitly that thresholds must come from representative healthy telemetry.

**2.2 – Thresholds from 100 healthy runs: over-fitting risk, cross-validation or held-out calibration? How does the 2-of-3 vote interact with the Poisson CUSUM?**
- False alarms were already counted on an independent test set (different random seed). The threshold-setting runs are never scored. Section 2.4 now says so.
- New threshold study (Section 3.2). Bootstrapping the 100 healthy runs moves the CUSUM and Kalman thresholds by at most 1.6 % and 4.2 %. Thresholds were also re-derived from random subsets of 25 and 50 healthy runs, with margins of 1.0, 1.1 and 1.25, and scored on the test set. With 100 runs and the 1.1 margin there are no false alarms. With 25–50 runs a 1.25 margin is needed, which lengthens median delays by at most 1.4 h.
- Alarm logic is now stated explicitly: alarm = (at least two of three drift detectors) OR (arc test). The arc test bypasses the vote because recycle frames are masked out of the drift detectors, so only the Poisson CUSUM can see arcing.

**2.3 – BOCPD never decides yet costs ~69 % of instructions: quantify the CUSUM+Kalman variant, include an abrupt-fault case, or recommend the reduced variant.**
Done on all three counts.
- The C code now has a compile-time switch that removes BOCPD. Both variants were cross-compiled and emulated with the same toolchain (Table 5). The reduced variant needs 2,224 B of code (vs 3,712 B), 512 B of state (vs 3,072 B) and 917 instructions per steady-state frame (vs 41,273). That is about 11–48 µs at 80 MHz (vs 0.52–0.81 ms). Alarms, isolation and actions were identical in the host test runs.
- Abrupt step faults were added (Table 6). This is the only case where BOCPD helps: alarms come 0.1–0.2 h sooner.
- BOCPD was also the least robust detector. It false-alarmed in every run under glitches and under correlated noise.
- The paper now **recommends CUSUM AND Kalman** as the flight configuration (Section 3.2, Conclusions).

**2.4 – Is the −25 V grid action beneficial, versus throttling or safe mode? How do the 6 h and three-action rules interact with slowly growing faults over 300 h? Physical basis for the arcing recovery.**
- The re-arming described in the paper is now implemented in both the Python reference and the C code (`fdir_rearm()`). After an action the detectors reset, offsets are re-fitted over 6 h, and detection resumes. A new multi-action closed-loop study (`closed_loop_multi.py`, Section 3.4) applies the safety rules over the full 300 h and compares four grid-erosion policies:
  - a single Va step;
  - repeated Va steps;
  - repeated throttling;
  - immediate safe mode.

  Each policy is run both with and without an assumed erosion penalty for more negative Va. Results (new Table 7, 100 runs each):
  - A single Va step leaves 49 % of runs backstreaming at end of life.
  - Repeated Va steps keep every run free of backstreaming while operating. All runs then reach the three-action limit and enter safe mode, a median 60 h after onset.
  - Repeated throttling reaches safe mode at about the same time (64 h), but loses 29 N s of impulse versus 2 N s for the Va steps, so the −25 V step is the better first action.
  - Immediate safe mode stops the thruster after 20 h.
  - The erosion penalty brings safe mode forward to 53 h but does not change the ranking.

  So the 6 h and three-action rules bound the autonomy as intended for a progressive fault. The study also exposed a weakness we now report: for arcing and RF loss, continuing drift after an effective first action triggers further same-class alarms. These spend the action budget and end in safe mode (82 % and 100 % of runs), even though the first RF action had already kept every run within the power envelope. The paper states that such re-alarms should be reported to the ground rather than acted on, and that this must be addressed before flight. The C implementation reproduces the Python action frames, and in 4 of 20 runs one post-re-arm decision picks a neighbouring class.
- The arcing recovery now has its physical basis stated (Section 2.5). Recycles come mainly from flakes and protrusions in the grid gap. Throttling lowers the CEX flux that produces sputtered material, and high-voltage conditioning (controlled discharges that clear flakes and whiskers) is the standard remedy. The size of the effect in the simulator remains an assumption, and is labelled as one.

**2.5 – Classifier: training-set size, class balance, feature standardisation, choice of the 60-min window, quantitative check of the "physical fingerprint" claim.**
Section 2.4 now gives:
- 300 training alarms, 60 per class (balanced);
- standardisation with the training mean and standard deviation;
- full-batch gradient descent with a small L2 penalty;
- int8 per-tensor quantisation (scale 127/max|W|) with Q4.4 inputs.

Section 3.3 adds:
- five-fold cross-validation (99 %);
- an evidence-window sweep: 0 min 98.0 %, 30 min 98.6 %, 60 min 99.4 %, 120 min 99.8 %, 240 min 100 %. So 60 min is an explicit speed–accuracy trade-off;
- permutation feature importance;
- a sign check of class means and weights against the expected signatures (17 of 18 agree, and the exception is explained).

The revised Table 4 reports class means and importance alongside the strongest weight.

---

## Reviewer #3

**3.1 – The abstract promised validation on real NEXT/NSTAR wear-test data and measured ARM deployment; the full paper is simulation plus emulation. Present it as a simulation/embedded feasibility study.**
Agreed. The paper is now framed as a simulation and embedded feasibility study throughout:
- The abstract, contribution (v) and a new "Scope" paragraph in the Introduction say so explicitly.
- We explain why real minute-resolution EP telemetry with labelled faults is not publicly available. The NSTAR/NEXT reports give trends sampled every few hundred hours, from much larger xenon thrusters. So they are used for the direction of fault signatures, not as test data.
- "Measured" was replaced by "estimated by cross-compilation and instruction-level emulation" wherever it described footprint or latency.
- A new Section 3.7 "Limitations and validation pathway" lists the next steps: replay of digitised NSTAR/NEXT trends, hardware-in-the-loop timing with the DWT cycle counter and supply-current measurement, ground-test telemetry, then flight.

**3.2 – Table 3 shows Kalman-only matching the 2-of-3 vote with equal or shorter delays, so the value of the ensemble is not established.**
Agreed for the nominal case. We added a dedicated Section 3.2, "Does detector fusion help?", that tests fusion under four conditions:
- uncertain thresholds;
- telemetry glitches;
- correlated noise;
- abrupt faults.

Findings:
1. Requiring CUSUM *and* Kalman to agree gives fewer false alarms than Kalman alone when thresholds rest on few healthy runs (12.0 vs 15.7 with 25 runs; 0 vs 2 with 100 runs and no margin).
2. Under glitches, CUSUM-and-Kalman keeps one false alarm. The 2-of-3 vote inherits CUSUM's false alarms (26 and 109) because BOCPD has already latched.
3. BOCPD helps only on small abrupt faults (0.1–0.2 h sooner), and fails under glitches and correlated noise.

We therefore recommend CUSUM AND Kalman, with the Kalman filter as the main detector. We also state that the benefit of fusion must still be confirmed on real telemetry.

**3.3 – Correct terminology, language and citation mismatches.**
- The paper was rebuilt and copy-edited throughout, with consistent British spelling (neutraliser, quantisation, standardised).
- Merged and hyphenated words from the PDF conversion are fixed.
- "Optimally tuned" limits became "tightly tuned".
- Several numbers were corrected: "up to nine times" became 5–11 times, and the BOCPD float32 error is now 9.3 × 10⁻⁵.
- Claims were tightened. Isolation accuracy, not every decision, is unchanged under fixed point. Re-arming is now implemented, not only described.
- The title matches the conference record.
- [TO DO before sending: Hardik checks refs 1, 18, 19 and 21 against the originals (see the hand-over notes), then replaces this line with "References were checked against the claims they support."]
