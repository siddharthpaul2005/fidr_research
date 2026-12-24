"""
Multi-action closed loop with re-arming (NAPC 2027 revision; reviewer 2, point 4).

The main study applies one action per run.  Here the onboard loop keeps running:
after an action the detectors are reset, the per-channel offset is re-fitted over a
6 h re-calibration window (thermal gain and noise level kept from the first 24 h),
and the 2-of-3 vote + arc test runs again.  A new alarm is isolated 60 min later and
acted on under the safety rules of fdir_cmd.c: at most one action per 6 h (always met
here, because re-calibration takes 6 h), at most 3 actions per fault class, a second
neutraliser switch is refused; a refused action puts the system in safe mode
(thruster off, waiting for the ground).

Policies:
  single         : one action, no re-arm (main study)
  repeat         : rule table with re-arming (the full onboard loop)
  GRID only:
  throttle       : grid erosion handled by -10 % throttle steps instead of Va steps
  safe           : first grid-erosion diagnosis puts the thruster in safe mode
GRID policies are run with kappa = 0 (Va steps do not change erosion rate) and
kappa = 0.2 (each -25 V step makes erosion 20 % faster, an assumption standing in for
the ground-test observation that a more negative Va accelerates grid erosion).
Throttling slows erosion in proportion to beam current (gamma = 1, assumed).

Same 100 test runs per class as run_experiments.py (seed 2), same noise seed (99)
as its closed-loop re-simulation.  Writes closed_loop_multi.json.
"""
import json, sys, time
import numpy as np
import thruster_sim as ts
import fdir as fd
import run_experiments as rx
import ground_vs_onboard as gv

N = rx.N
REARM = 6 * 60          # re-calibration window after an action [min]
MAX_PER_CLASS = 3
GAMMA = 1.0
BIG = 10 ** 9


def regenerate_test():
    """same scenario parameters and temperature as rx.run_set(rx.N_TEST, seed=2)."""
    rng = np.random.default_rng(2); out = {}
    for fault, n_runs in rx.N_TEST.items():
        p = ts.make_scenarios(n_runs, fault, N, rng)
        _, _, Tp, _ = ts.simulate(p, N, rng)
        out[fault] = (p, Tp)
    return out


def calib(r, dT, mask):
    """offset, thermal gain and residual sd from the first 24 h (as fd.normalised_residuals)."""
    w = (~mask[:, :, :fd.CAL_N]).astype(float)
    x = np.broadcast_to(dT[:, None, :fd.CAL_N], w.shape); rr = r[:, :, :fd.CAL_N]
    sw = w.sum(2); sx = (w * x).sum(2); sy = (w * rr).sum(2)
    sxx = (w * x * x).sum(2); sxy = (w * x * rr).sum(2)
    beta = (sw * sxy - sx * sy) / (sw * sxx - sx * sx)
    mu = (sy - beta * sx) / sw
    e = rr - mu[:, :, None] - beta[:, :, None] * x
    sd = np.sqrt((w * e * e).sum(2) / sw)
    return mu, beta, sd


def detect_segment(z, narc, thr, start):
    """detectors on a batch of aligned segments; returns VOTE alarm index (-1 none), kb, ac."""
    cs = fd.cusum(z); kt, kb, _ = fd.kalman_bias(z); bo = fd.bocpd(z); ac = fd.poisson_cusum(narc)
    st = dict(CUSUM=cs.max(1), KF=kt.max(1), BOCPD=rx.rolling_min(bo.max(1).astype(np.float32), rx.PERSIST_BOCPD),
              ARC=ac)
    t = lambda x: np.where(x < 0, BIG, x)
    a = {k: t(fd.first_crossing(st[k], thr[k], start=start)) for k in st}
    s3 = np.sort(np.stack([a["CUSUM"], a["KF"], a["BOCPD"]]), 0)
    v = np.minimum(s3[1], a["ARC"])
    return np.where(v >= BIG, -1, v), kb, ac


def run_policy(fault, p, Tp, thr, qm, policy, kappa):
    n_runs = len(p["t0"]); events = []
    n_act = np.zeros((n_runs, 6), int); safe_t = np.full(n_runs, np.inf)
    last_t = np.full(n_runs, -1.0); done = np.zeros(n_runs, bool)
    log = [[] for _ in range(n_runs)]
    g, _ = ts.simulate(p, N, None, model=True, Tp=Tp)
    dT = Tp - 20.0
    rnd = 0
    while True:
        rec = dict(events=events, gamma=GAMMA if fault == "GRID" else 0.0, kappa=kappa)   # paired noise in every round
        y, narc, _, truth = ts.simulate(p, N, np.random.default_rng(99), recovery=rec, Tp=Tp)
        if rnd > 0 and (policy == "single" or done.all()):
            break
        r = y - g; mask = narc[:, None, :] > 0
        mu0, beta, sd = calib(r, dT, mask)
        act_now = np.zeros(n_runs, int); t_now = np.full(n_runs, np.inf)
        live = np.where(~done)[0]
        if rnd == 0:
            z = (r - mu0[:, :, None] - beta[:, :, None] * dT[:, None, :]) / sd[:, :, None]
            z = np.where(mask, 0.0, z).astype(np.float32)
            seg0 = np.zeros(n_runs, int); start = fd.CAL_N
            alarm, kb, ac = detect_segment(z[live], narc[live], thr, start)
            zz = z[live]
        else:
            seg0 = (last_t + REARM).astype(int)
            zz = np.zeros((len(live), 5, N), np.float32); nn = np.zeros((len(live), N), narc.dtype)
            for j, i in enumerate(live):
                s0, s1 = int(last_t[i]), int(min(last_t[i] + REARM, N))
                e = r[i] - beta[i][:, None] * dT[i][None, :]
                m = ~mask[i, :, s0:s1]
                mu_new = np.where(m.any(1), (e[:, s0:s1] * m).sum(1) / np.maximum(m.sum(1), 1), mu0[i])
                if seg0[i] < N:
                    zi = (e[:, seg0[i]:] - mu_new[:, None]) / sd[i][:, None]
                    zi = np.where(mask[i, :, seg0[i]:], 0.0, zi)
                    zz[j, :, :N - seg0[i]] = zi; nn[j, :N - seg0[i]] = narc[i, seg0[i]:]
            alarm, kb, ac = detect_segment(zz, nn, thr, 0)
        for j, i in enumerate(live):
            a = alarm[j]
            L = N - seg0[i]
            if a < 0 or a + rx.ISO_WIN >= L:
                done[i] = True; continue
            t_iso_rel = a + rx.ISO_WIN
            X = fd.features(kb[j:j + 1], zz[j:j + 1], ac[j:j + 1], np.array([t_iso_rel]))
            cls = int(fd.predict_q(qm, X)[0]); action = cls + 1
            t_abs = seg0[i] + t_iso_rel
            if fault == "GRID" and cls == 0 and policy == "throttle": action = 5
            if fault == "GRID" and cls == 0 and policy == "safe":
                safe_t[i] = t_abs; done[i] = True; log[i].append(("SAFE", int(t_abs), cls)); continue
            refused = n_act[i, action] >= MAX_PER_CLASS or (action == 2 and n_act[i, 2] >= 1)
            if refused:
                safe_t[i] = t_abs; done[i] = True; log[i].append(("SAFE", int(t_abs), cls)); continue
            n_act[i, action] += 1; act_now[i] = action; t_now[i] = t_abs; last_t[i] = t_abs
            log[i].append((int(action), int(t_abs), cls))
            if policy == "single" or t_abs + REARM >= N:
                done[i] = True
        if (act_now > 0).any():
            events.append((t_now.copy(), act_now.copy()))
        rnd += 1
        print(f"    {fault}/{policy}/k{kappa}: round {rnd}, new actions {int((act_now > 0).sum())}, "
              f"safe {int(np.isfinite(safe_t).sum())}", flush=True)
        if rnd > 8:
            break
    return y, narc, truth, safe_t, n_act, log


def summarise(fault, p, y, narc, truth, safe_t, n_act, log):
    t0 = p["t0"]; n_runs = len(t0)
    tt = np.arange(N)[None, :]
    on = tt < safe_t[:, None]                            # thruster still operating
    y = y.copy(); truth = dict(truth); narc = narc * on
    truth["i_ebs"] = truth["i_ebs"] * on; truth["vn_d"] = truth["vn_d"] * on
    thr_ = truth["throttle"] if np.ndim(truth["throttle"]) else np.ones_like(y[:, 3])
    y[:, 3] = np.where(on, y[:, 3] / thr_, ts.MDOT_SET)  # flow deficit relative to the commanded flow
    y[:, 2] = np.where(on, y[:, 2], 0.0)
    dmg, label = gv.damage(fault, y, narc, truth, t0)
    after = tt >= t0[:, None]
    thrust_on = np.where(on, truth["thrust_mN"], gv.T_NOM_mN)  # impulse lost while operating only
    imp = ((gv.T_NOM_mN - thrust_on) * 1e-3 * 60.0 * after).sum(1)
    safe_h = np.where(np.isfinite(safe_t), (N - np.minimum(safe_t, N)) / 60, 0.0)
    nact = n_act[:, 1:].sum(1)
    out = dict(metric=label, damage_mean=float(dmg.mean()), impulse_lost_Ns=float(imp.mean()),
               actions_mean=float(nact.mean()), actions_hist={int(k): int((nact == k).sum()) for k in range(0, 10)
                                                              if (nact == k).any()},
               safe_mode_runs=int(np.isfinite(safe_t).sum()),
               safe_mode_hours_mean=float(safe_h.mean()),
               onset_to_safe_med_h=float(np.median((safe_t[np.isfinite(safe_t)] - t0[np.isfinite(safe_t)]) / 60))
               if np.isfinite(safe_t).any() else None,
               example=log[0], n=n_runs)
    if fault == "GRID":
        last = slice(N - 600, N)
        out["ebs_final10h_runs"] = float((truth["i_ebs"][:, last].mean(1) > 0.01).mean())
        out["final_erosion_mean"] = float(truth["e"][:, -1].mean())
    return out


def main():
    t_start = time.time()
    R = json.load(open("results.json")); thr = R["thresholds"]; m = R["model"]
    qm = dict(Wq=np.array(m["Wq"]), bq=np.array(m["bq"]), mu=np.array(m["mu"]), sd=np.array(m["sd"]), in_scale=16.0)
    test = regenerate_test()
    only = sys.argv[1:]
    plan = []
    for f in fd.CLASSES:
        if only and f not in only: continue
        if f == "GRID":
            for kappa in (0.0, 0.2):
                for pol in ("single", "repeat", "throttle", "safe"):
                    plan.append((f, pol, kappa))
        else:
            for pol in ("single", "repeat"):
                plan.append((f, pol, 0.0))
    try:
        out = json.load(open("closed_loop_multi.json"))
    except FileNotFoundError:
        out = {}
    out.setdefault("config", dict(rearm_h=REARM / 60, max_per_class=MAX_PER_CLASS, gamma=GAMMA))
    for f, pol, kappa in plan:
        p, Tp = test[f]
        y, narc, truth, safe_t, n_act, log = run_policy(f, p, Tp, thr, qm, pol, kappa)
        s = summarise(f, p, y, narc, truth, safe_t, n_act, log)
        out.setdefault(f, {})[f"{pol}_k{kappa}"] = s
        json.dump(out, open("closed_loop_multi.json", "w"), indent=1)
        print(f"  {f} {pol} kappa={kappa}: damage {s['damage_mean']:.1f} ({s['metric']}), impulse lost "
              f"{s['impulse_lost_Ns']:.1f} N s, actions {s['actions_mean']:.2f} {s['actions_hist']}, "
              f"safe {s['safe_mode_runs']}" + (f", EBS final10h {s['ebs_final10h_runs']:.2f}" if f == 'GRID' else ""),
              flush=True)
        del y, narc, truth
    out["runtime_s"] = time.time() - t_start
    json.dump(out, open("closed_loop_multi.json", "w"), indent=1)


if __name__ == "__main__":
    main()
