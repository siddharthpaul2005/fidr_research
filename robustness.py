"""
Robustness study for the reviewer questions (NAPC 2027 revision):
  R3  - does the 2-of-3 vote add anything over a single detector (Kalman only)?
  R2.1 - sensitivity to noise colour (correlated PPU noise) and fault growth rate.
  R2.3 - behaviour on abrupt (step) faults, the case BOCPD is meant for.

Conditions (each compared with the main-study thresholds from results.json, and with
thresholds re-calibrated on 100 healthy training runs generated under the same condition):
  rho0.5 / rho0.8 / rho0.95 : AR(1) sensor noise, same marginal sigma
  glitch1e-3 / glitch1e-2   : one-frame +/-8 sigma outliers per frame and channel
  step0.25 / step0.1        : faults appear as steps (tau = 1 min), severity x0.25 / x0.1
  slow_x4 / fast_x0.25      : fault growth time tau x4 / x0.25

Detector configurations, all combined with the Poisson arc test as in the paper:
  CUSUM, KF, BOCPD (single), CK = CUSUM AND Kalman, VOTE = 2-of-3, OR = any.
Writes robustness.json.
"""
import json, sys, time
import numpy as np
import thruster_sim as ts
import fdir as fd
import run_experiments as rx

N = rx.N
CONFIGS = ["CUSUM", "KF", "BOCPD", "CK", "VOTE", "OR"]
BIG = 10 ** 9


def alarm_set(d, thr):
    st = rx.system_stats(d)
    a = {k: fd.first_crossing(st[k], thr[k]) for k in st}
    t = lambda x: np.where(x < 0, BIG, x)
    arc = t(a["ARC"])
    out = {k: np.minimum(t(a[k]), arc) for k in ("CUSUM", "KF", "BOCPD")}
    out["CK"] = np.minimum(np.maximum(t(a["CUSUM"]), t(a["KF"])), arc)
    s3 = np.sort(np.stack([t(a["CUSUM"]), t(a["KF"]), t(a["BOCPD"])]), axis=0)
    out["VOTE"] = np.minimum(s3[1], arc)
    out["OR"] = np.minimum(s3[0], arc)
    return {k: np.where(v >= BIG, -1, v) for k, v in out.items()}


def metrics(data, thr):
    fa = {k: 0 for k in CONFIGS}; fa_runs_nom = {k: 0 for k in CONFIGS}
    expo = {k: 0.0 for k in CONFIGS}; det = {}
    for d in data:
        a = alarm_set(d, thr); t0 = d["p"]["t0"]
        for k in CONFIGS:
            ak = a[k]
            pre = (ak >= 0) & (ak < t0)
            fa[k] += int(pre.sum())
            if d["fault"] == "NOM":
                fa_runs_nom[k] += int(pre.sum())
            end = np.minimum(np.where(np.isinf(t0), N, t0), np.where(ak >= 0, ak, N))
            expo[k] += float(np.clip(end - fd.CAL_N, 0, None).sum() / 60)
            if d["fault"] == "NOM":
                continue
            ok = ak >= t0
            dl = (ak[ok] - t0[ok]) / 60
            det.setdefault(d["fault"], {})[k] = dict(
                pd=float(ok.mean()),
                delay_med_h=float(np.median(dl)) if ok.any() else None)
    far = {k: dict(false_alarms=fa[k], healthy_runs_with_fa=fa_runs_nom[k], exposure_h=round(expo[k], 1))
           for k in CONFIGS}
    return det, far


def patched(sim_kw=None, scen=None):
    """Context: monkey-patch the simulator / scenario generator for one condition."""
    orig_sim, orig_scen = ts.simulate, ts.make_scenarios

    def sim(p, n, rng, recovery=None, model=False, Tp=None, **kw):
        if model:
            return orig_sim(p, n, rng, recovery=recovery, model=True, Tp=Tp)
        return orig_sim(p, n, rng, recovery=recovery, Tp=Tp, **(sim_kw or {}))

    def mk(n_runs, fault, n, rng, onset_range=(50 * 60, 150 * 60)):
        p = orig_scen(n_runs, fault, n, rng, onset_range)
        if scen and fault != "NOM":
            scen(p, fault)
        return p
    return orig_sim, orig_scen, sim, mk


def step(scale):
    def f(p, fault):
        p["tau"][:] = 1.0
        if fault == "ARC":
            p["sev"] = ts.LAMBDA0 + scale * (p["sev"] - ts.LAMBDA0)
        else:
            p["sev"] = scale * p["sev"]
    return f


def tau_scale(k):
    def f(p, fault):
        p["tau"] = p["tau"] * k
    return f


CONDITIONS = {
    "rho0.5": dict(sim_kw=dict(noise_rho=0.5)),
    "rho0.8": dict(sim_kw=dict(noise_rho=0.8)),
    "rho0.95": dict(sim_kw=dict(noise_rho=0.95)),
    "glitch1e-3": dict(sim_kw=dict(glitch_p=1e-3)),
    "glitch1e-2": dict(sim_kw=dict(glitch_p=1e-2)),
    "step0.25": dict(scen=step(0.25)),
    "step0.1": dict(scen=step(0.1)),
    "slow_x4": dict(scen=tau_scale(4.0)),
    "fast_x0.25": dict(scen=tau_scale(0.25)),
}
N_TEST = dict(NOM=100, GRID=50, CATH=50, ARC=50, FEED=50, RF=50)


def main():
    names = sys.argv[1:] or list(CONDITIONS)
    thr_main = json.load(open("results.json"))["thresholds"]
    try:
        out = json.load(open("robustness.json"))
    except FileNotFoundError:
        out = {}
    for i, name in enumerate(names):
        c = CONDITIONS[name]; t_start = time.time()
        orig_sim, orig_scen, sim, mk = patched(c.get("sim_kw"), c.get("scen"))
        ts.simulate, ts.make_scenarios = sim, mk
        try:
            res = dict(config=dict(sim_kw=c.get("sim_kw"), n_test=N_TEST))
            if "sim_kw" in c:   # noise conditions change healthy behaviour -> also re-calibrate
                train = rx.run_set(dict(NOM=100), seed=1000 + i)
                thr_re = rx.calibrate(train); del train
                res["thr_recal"] = thr_re
            test = rx.run_set(N_TEST, seed=2000 + i)
            det, far = metrics(test, thr_main)
            res["main_thr"] = dict(detection=det, far=far)
            if "thr_recal" in res:
                det2, far2 = metrics(test, res["thr_recal"])
                res["recal_thr"] = dict(detection=det2, far=far2)
            del test
        finally:
            ts.simulate, ts.make_scenarios = orig_sim, orig_scen
        res["runtime_s"] = round(time.time() - t_start, 1)
        out[name] = res
        json.dump(out, open("robustness.json", "w"), indent=1)
        print(f"== {name} ({res['runtime_s']} s)", flush=True)
        for tag in ("main_thr", "recal_thr"):
            if tag not in res: continue
            fa = {k: v["false_alarms"] for k, v in res[tag]["far"].items()}
            print(f"  [{tag}] false alarms:", fa, flush=True)
            for f, v in res[tag]["detection"].items():
                print("   ", f, {k: (round(x["pd"], 2), x["delay_med_h"] and round(x["delay_med_h"], 1))
                                 for k, x in v.items()}, flush=True)


if __name__ == "__main__":
    main()
