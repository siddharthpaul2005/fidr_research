"""
Figures of the revised NAPC 2027 paper, regenerated from code and result files.

  paper/fig1_pipeline.png    – pipeline diagram (revised: CUSUM AND Kalman recommended, re-arm)
  paper/fig2_neutraliser.png – one neutraliser-wear run: raw V_n vs fixed limit, and FDIR residual
  paper/fig3_ground.png      – onboard vs ground-in-the-loop (from ground_vs_onboard*.json)

Needs: results.json, extra_analyses.json, ground_vs_onboard.json, ground_vs_onboard_fast.json
(all produced by the scripts in README steps 3, 9 and 10).  Run from the repository root:
    python paper_figures.py
"""
import json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
import thruster_sim as ts, fdir as fd
import run_experiments as rx
from extra_analyses import limit_alarm

OUT = "paper"
os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                     "font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": "#52514e", "xtick.color": "#52514e", "ytick.color": "#52514e",
                     "axes.grid": True, "grid.color": "#e6e5e0", "grid.linewidth": 0.6,
                     "savefig.dpi": 300, "figure.facecolor": "white"})
CAT = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4"]
INK, INK2, RED = "#0b0b0b", "#52514e", "#e34948"
R = json.load(open("results.json"))
E = json.load(open("extra_analyses.json"))

# ------------------------------------------------------------------ Fig 1: pipeline
fig, ax = plt.subplots(figsize=(6.8, 2.8)); ax.axis("off"); ax.set_xlim(0, 100); ax.set_ylim(-6, 40)
boxes = [(1, 14, 15, 14, "PPU telemetry\n(1 frame / 60 s)\nIb, Ia, P$_{RF}$, ṁ,\nV$_n$, recycles, T"),
         (20, 14, 15, 14, "Nominal\nmodel g(u)\n+ 24 h self-\ncalibration\n→ residuals z"),
         (39, 22, 19, 14, "Drift detection\nCUSUM AND Kalman\nbias/drift\n(optional: + BOCPD,\n2-of-3 vote)"),
         (39, 2, 19, 13, "Poisson CUSUM\non recycle count\n(arcing)"),
         (62, 14, 16, 14, "Isolation\nint8 linear\nclassifier\n(5 classes,\n60 min window)"),
         (82, 14, 17, 14, "Recovery\nrule table →\nVa step, spare\nneutraliser,\nthrottle, heater")]
for x, y, w, h, t in boxes:
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4,rounding_size=1.5",
                                fc="#f3f6fb", ec=CAT[0], lw=1.0))
    ax.text(x + w / 2, y + h / 2, t, ha="center", va="center", fontsize=6.5, color=INK)
arr = dict(arrowstyle="-|>", color=INK2, lw=0.9)
for a, b in [((16.4, 21), (19.6, 21)), ((35.4, 23), (38.6, 28)), ((35.4, 19), (38.6, 9)),
             ((58.4, 28), (61.6, 23)), ((58.4, 9), (61.6, 19)), ((78.4, 21), (81.6, 21))]:
    ax.annotate("", xy=b, xytext=a, arrowprops=arr)
ax.plot([90.5, 90.5, 27.5], [13.4, -1.5, -1.5], color=CAT[1], lw=0.9)
ax.annotate("", xy=(27.5, 13.4), xytext=(27.5, -1.5), arrowprops=dict(arrowstyle="-|>", color=CAT[1], lw=0.9))
ax.text(62, -4.8, "safety checks (6 h, 3 actions/class → safe mode); re-arm and 6 h offset re-fit after each action",
        ha="center", fontsize=6.3, color=CAT[1])
fig.savefig(f"{OUT}/fig1_pipeline.png", bbox_inches="tight"); plt.close(fig)
print("fig1 written")

# ------------------------------------------------------------------ Fig 2: neutraliser example
N = rx.N
rng = np.random.default_rng(7)
p = ts.make_scenarios(1, "CATH", N, rng, onset_range=(60 * 60, 60 * 60))   # onset at 60 h
y, narc, Tp, _ = ts.simulate(p, N, rng)
g, _ = ts.simulate(p, N, rng, model=True, Tp=Tp)
z = fd.normalised_residuals(y, g, narc, Tp)
thr = R["thresholds"]
cs, kt = fd.cusum(z).max(1), fd.kalman_bias(z)[0].max(1)
a_c = fd.first_crossing(cs, thr["CUSUM"])[0]
a_k = fd.first_crossing(kt, thr["KF"])[0]
a_fdir = max(a_c, a_k) if min(a_c, a_k) >= 0 else -1          # CUSUM AND Kalman
lim = [tuple(E["limits"][c]) for c in ["Ib", "Ia", "Prf", "mdot", "Vn"]]
a_lim = limit_alarm(y, narc, lim, E["limits"]["recycles_per_24h_max"])[0]
t0 = p["t0"][0]; th = np.arange(N) / 60; VN = 4
fig, (a1, a2) = plt.subplots(2, 1, figsize=(3.3, 3.4), sharex=True)
a1.plot(th, y[0, VN], color=CAT[0], lw=0.3)
a1.axhline(lim[VN][1], color=INK2, ls="--", lw=0.8)
a1.text(298, lim[VN][1] - 0.9, "fixed upper limit", ha="right", fontsize=6.5, color=INK2)
a1.set_ylabel("$V_n$ [V]"); a1.set_title("(a) raw neutraliser voltage (what limit checks see)", fontsize=7.5, loc="left")
k = 60; zs = np.convolve(z[0, VN], np.ones(k) / k, mode="same"); zs[:k] = zs[-k:] = np.nan
a2.plot(th, zs, color=CAT[0], lw=1.0)
a2.set_ylabel("residual $z$ (1 h mean)"); a2.set_xlabel("time [h]")
a2.set_title("(b) normalised residual (what the FDIR sees)", fontsize=7.5, loc="left")
for ax in (a1, a2):
    ax.axvline(t0 / 60, color=INK2, ls="--", lw=0.9, label="fault onset")
    if a_fdir >= 0: ax.axvline(a_fdir / 60, color=RED, lw=1.1, label=f"FDIR alarm (+{(a_fdir - t0) / 60:.0f} h)")
    if a_lim >= 0: ax.axvline(a_lim / 60, color=CAT[3], lw=1.1, label=f"limit alarm (+{(a_lim - t0) / 60:.0f} h)")
    ax.set_xlim(0, 300)
a2.legend(fontsize=6.5, frameon=False, loc="lower right")
fig.tight_layout(); fig.savefig(f"{OUT}/fig2_neutraliser.png", bbox_inches="tight"); plt.close(fig)
print(f"fig2 written: onset {t0/60:.0f} h, FDIR alarm +{(a_fdir-t0)/60:.1f} h, limit alarm +{(a_lim-t0)/60:.1f} h")

# ------------------------------------------------------------------ Fig 3: onboard vs ground
G = json.load(open("ground_vs_onboard.json"))["faults"]
F = json.load(open("ground_vs_onboard_fast.json"))["faults"]
CLS = ["GRID", "CATH", "ARC", "FEED", "RF"]
XL = ["Grid\nerosion", "Neutraliser\nwear", "Arcing", "Feed\ndegradation", "RF circuit"]
SC = [("onboard", "Onboard FDIR"), ("ground_fast", "Ground: pass every 6 h, 2 h analysis"),
      ("ground_typical", "Ground: every 12 h, 8 h analysis"), ("ground_slow", "Ground: every 24 h, 24 h analysis")]
fig, (a1, a2) = plt.subplots(1, 2, figsize=(6.9, 2.5))
w = 0.2; x = np.arange(5)
for i, (k, lab) in enumerate(SC):
    a1.bar(x + (i - 1.5) * w, [G[f][k]["fix_delay_med_h"] for f in CLS], w, color=CAT[i], label=lab)
    pct = [100 * F[f][k]["damage_mean"] / F[f]["no_action"]["damage_mean"] if F[f]["no_action"]["damage_mean"] > 0 else 0
           for f in CLS]
    a2.bar(x + (i - 1.5) * w, pct, w, color=CAT[i])
for ax in (a1, a2):
    ax.set_xticks(x); ax.set_xticklabels(XL, fontsize=7); ax.grid(axis="x", visible=False)
a1.set_ylabel("onset → corrective command [h]"); a1.set_title("(a) time to fix, nominal fault growth (median)", fontsize=8, loc="left")
a2.set_ylabel("damage after onset [% of no action]"); a2.set_title("(b) damage, fast fault growth (×10)", fontsize=8, loc="left")
fig.legend(ncol=4, fontsize=6.8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, 1.07))
fig.tight_layout(); fig.savefig(f"{OUT}/fig3_ground.png", bbox_inches="tight"); plt.close(fig)
print("fig3 written")
