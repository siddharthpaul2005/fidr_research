"""
Extra analyses for the NAPC 2027 revision (reviewer 2, points 2 and 5).

A4  Threshold robustness ("100 healthy runs - risk of over-fitting?")
    - bootstrap spread of each threshold over the 100 healthy training runs;
    - thresholds re-derived from random subsets of 25 / 50 / 100 healthy training
      runs with margins 1.0 / 1.1 / 1.25, each evaluated on the independent test set
      (seed 2), for Kalman-only, CUSUM AND Kalman, and the 2-of-3 vote.
A6  Classifier details
    - training-set size and class balance, standardisation constants;
    - 5-fold cross-validated accuracy on the training alarms;
    - isolation-window sweep (0-240 min after the alarm);
    - permutation feature importance on the test set;
    - class-mean Kalman biases versus the expected physical signature (Table 2).
Regenerates exactly the same training (seed 1) and test (seed 2) runs as run_experiments.py.
Writes extra_analyses3.json.
"""
import json, time
import numpy as np
import fdir as fd
import run_experiments as rx

N = rx.N
BIG = 10 ** 9
FEAT = ["bias Ib", "bias Ia", "bias Prf", "bias mdot", "bias Vn", "arc score", "Vn noise", "total drift"]
# expected sign of the class-mean feature, from the injected physics (Table 2); 0 = no claim
EXPECTED = {"GRID": {1: +1, 2: +1}, "CATH": {4: +1, 6: +1}, "ARC": {5: +1},
            "FEED": {3: -1, 1: -1, 2: +1}, "RF": {2: +1}}


def first_cross_fast(stat, thr):
    above = stat > thr
    above[:, :fd.CAL_N] = False
    return np.where(above.any(1), above.argmax(1), -1)


def precompute(data):
    """per group: raw statistics, and BOCPD (15-frame persistence) as a rolling min."""
    out = []
    for d in data:
        st = rx.system_stats(d)
        out.append(dict(fault=d["fault"], t0=d["p"]["t0"], st=st))
    return out


def eval_thr(pre, thr, cache):
    fa = {"KF": 0, "CK": 0, "VOTE": 0}; delays = {}; pd = {}
    for g in pre:
        t = lambda x: np.where(x < 0, BIG, x)
        c = t(first_cross_fast(g["st"]["CUSUM"], thr["CUSUM"]))
        k = t(first_cross_fast(g["st"]["KF"], thr["KF"]))
        a = t(first_cross_fast(g["st"]["ARC"], thr["ARC"]))
        key = (g["fault"], thr["BOCPD"])
        if key not in cache:
            cache[key] = t(first_cross_fast(g["st"]["BOCPD"], thr["BOCPD"]))
        b = cache[key]
        s3 = np.sort(np.stack([c, k, b]), 0)
        al = dict(KF=np.minimum(k, a), CK=np.minimum(np.maximum(c, k), a), VOTE=np.minimum(s3[1], a))
        t0 = g["t0"]
        for kk, v in al.items():
            v = np.where(v >= BIG, -1, v)
            fa[kk] += int(((v >= 0) & (v < t0)).sum())
            if g["fault"] != "NOM" and kk == "VOTE":
                ok = v >= t0
                pd[g["fault"]] = float(ok.mean())
                delays[g["fault"]] = float(np.median((v[ok] - t0[ok]) / 60)) if ok.any() else None
    return fa, pd, delays


def thr_from(maxes, idx, margin):
    thr = {}
    for k, m in maxes.items():
        mm = m[idx].max()
        thr[k] = float(min(mm * min(margin, 1.05) if margin > 1 else mm, 0.9999)) if k == "BOCPD" \
            else float(mm * margin)
    return thr


def main():
    t_start = time.time()
    R = json.load(open("results.json"))
    print("training set"); train = rx.run_set(rx.N_TRAIN, seed=1)
    thr = rx.calibrate(train)
    assert all(abs(thr[k] - R["thresholds"][k]) < 1e-9 * max(1, abs(thr[k])) for k in thr), "train set differs"
    print("test set"); test = rx.run_set(rx.N_TEST, seed=2)
    out = {}

    # ------------------------------------------------------------ A4
    nom = [d for d in train if d["fault"] == "NOM"][0]
    st = rx.system_stats(nom)
    maxes = {k: v[:, fd.CAL_N:].max(1) for k, v in st.items()}
    rng = np.random.default_rng(123)
    boot = {k: [] for k in maxes}
    for _ in range(2000):
        idx = rng.integers(0, 100, 100)
        for k, v in thr_from(maxes, idx, 1.10).items():
            boot[k].append(v)
    out["threshold_bootstrap"] = {k: dict(main=R["thresholds"][k], p5=float(np.percentile(v, 5)),
                                          p50=float(np.percentile(v, 50)), p95=float(np.percentile(v, 95)))
                                  for k, v in boot.items()}
    out["healthy_train_max_stats"] = {k: dict(max=float(v.max()), p95=float(np.percentile(v, 95)),
                                              median=float(np.median(v))) for k, v in maxes.items()}
    pre = precompute(test); cache = {}
    grid = []
    for n_cal in (25, 50, 100):
        reps = 1 if n_cal == 100 else 20
        for margin in (1.0, 1.10, 1.25):
            rows = []
            for r in range(reps):
                idx = np.arange(100) if n_cal == 100 else rng.choice(100, n_cal, replace=False)
                th = thr_from(maxes, idx, margin)
                fa, pd, dl = eval_thr(pre, th, cache)
                rows.append(dict(fa=fa, pd=pd, delay=dl))
            agg = dict(n_cal=n_cal, margin=margin, reps=reps)
            for kk in ("KF", "CK", "VOTE"):
                v = [x["fa"][kk] for x in rows]
                agg[f"fa_{kk}_mean"] = float(np.mean(v)); agg[f"fa_{kk}_max"] = int(np.max(v))
                agg[f"fa_{kk}_reps_with_fa"] = int(np.sum(np.array(v) > 0))
            agg["vote_pd_min"] = {f: float(min(x["pd"][f] for x in rows)) for f in rows[0]["pd"]}
            agg["vote_delay_med_mean"] = {f: float(np.mean([x["delay"][f] for x in rows])) for f in rows[0]["delay"]}
            grid.append(agg)
            print(f"  n_cal={n_cal} margin={margin}: FA KF/CK/VOTE mean "
                  f"{agg['fa_KF_mean']:.2f}/{agg['fa_CK_mean']:.2f}/{agg['fa_VOTE_mean']:.2f} "
                  f"(reps with FA {agg['fa_KF_reps_with_fa']}/{agg['fa_CK_reps_with_fa']}/{agg['fa_VOTE_reps_with_fa']} of {reps})",
                  flush=True)
    out["threshold_grid"] = grid
    del pre, cache

    # ------------------------------------------------------------ A6
    rx.ISO_WIN = 60
    Xtr, ytr, _ = rx.iso_dataset(train, thr)
    Xte, yte, _ = rx.iso_dataset(test, thr)
    model = fd.train_logreg(Xtr, ytr, 5); qm = fd.quantise_model(model)
    acc_q = float((fd.predict_q(qm, Xte) == yte).mean())
    out["classifier"] = dict(
        n_train=int(len(ytr)), train_per_class={c: int((ytr == i).sum()) for i, c in enumerate(fd.CLASSES)},
        n_test=int(len(yte)), test_per_class={c: int((yte == i).sum()) for i, c in enumerate(fd.CLASSES)},
        standardisation=dict(mu=dict(zip(FEAT, map(float, model["mu"]))), sd=dict(zip(FEAT, map(float, model["sd"])))),
        acc_int8_test=acc_q, matches_results_json=bool(abs(acc_q - R["iso"]["acc_int8"]) < 1e-12),
        training=dict(optimiser="full-batch gradient descent", lr=0.2, epochs=3000, l2=1e-3))
    # 5-fold CV on the training alarms
    rng = np.random.default_rng(5); perm = rng.permutation(len(ytr)); folds = np.array_split(perm, 5); cv = []
    for f in folds:
        trn = np.setdiff1d(perm, f)
        m = fd.quantise_model(fd.train_logreg(Xtr[trn], ytr[trn], 5))
        cv.append(float((fd.predict_q(m, Xtr[f]) == ytr[f]).mean()))
    out["classifier"]["cv5_int8_acc"] = dict(folds=cv, mean=float(np.mean(cv)))
    print("  classifier:", out["classifier"]["train_per_class"], "test acc", acc_q, "cv", np.round(cv, 3), flush=True)

    # isolation-window sweep
    sweep = {}
    for W in (0, 15, 30, 60, 120, 240):
        rx.ISO_WIN = W
        a, b, _ = rx.iso_dataset(train, thr); c, d, _ = rx.iso_dataset(test, thr)
        m = fd.train_logreg(a, b, 5); q = fd.quantise_model(m)
        pq = fd.predict_q(q, c)
        cm = np.zeros((5, 5), int)
        for i, j in zip(d, pq): cm[i, j] += 1
        sweep[W] = dict(acc_float=float((fd.predict(m, c) == d).mean()), acc_int8=float((pq == d).mean()),
                        n=int(len(d)), errors=int((pq != d).sum()), cm_int8=cm.tolist())
        print(f"  window {W} min: int8 acc {sweep[W]['acc_int8']:.3f} ({sweep[W]['errors']} errors)", flush=True)
    rx.ISO_WIN = 60
    out["window_sweep"] = sweep

    # permutation importance (int8 model, window 60)
    rng = np.random.default_rng(9); imp = {}
    for j, name in enumerate(FEAT):
        drops = []
        for _ in range(30):
            Xp = Xte.copy(); Xp[:, j] = rng.permutation(Xp[:, j])
            drops.append(acc_q - float((fd.predict_q(qm, Xp) == yte).mean()))
        imp[name] = dict(mean_drop=float(np.mean(drops)), sd=float(np.std(drops)))
    out["permutation_importance"] = imp
    print("  permutation importance:", {k: round(v["mean_drop"], 3) for k, v in imp.items()}, flush=True)

    # class-mean features vs expected physics signature
    sig = {}; agree = 0; total = 0
    W = np.array(model["W"])
    for i, cname in enumerate(fd.CLASSES):
        xm = Xte[yte == i].mean(0)
        zs = (xm - model["mu"]) / model["sd"]
        checks = []
        for j, s in EXPECTED[cname].items():
            ok_mean = bool(np.sign(xm[j] if j < 5 else zs[j]) == s)
            ok_w = bool(np.sign(W[j, i]) == s)
            checks.append(dict(feature=FEAT[j], expected=s, class_mean=float(xm[j]),
                               class_mean_std=float(zs[j]), weight=float(W[j, i]),
                               mean_sign_ok=ok_mean, weight_sign_ok=ok_w))
            agree += ok_mean + ok_w; total += 2
        contrib = W[:, i] * zs
        sig[cname] = dict(checks=checks, class_mean_bias_sigma=dict(zip(FEAT[:5], map(float, xm[:5]))),
                          top_contribution=FEAT[int(np.argmax(contrib))])
    out["signature_check"] = dict(per_class=sig, sign_agreement=f"{agree}/{total}")
    print("  signature sign agreement:", agree, "/", total,
          {c: v["top_contribution"] for c, v in sig.items()}, flush=True)

    out["runtime_s"] = time.time() - t_start
    json.dump(out, open("extra_analyses3.json", "w"), indent=1)


if __name__ == "__main__":
    main()
