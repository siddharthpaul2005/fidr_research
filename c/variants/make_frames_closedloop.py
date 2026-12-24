"""Closed-loop telemetry with repeated actions (Python reference, closed_loop_multi.py,
policy 'repeat') for the first 4 test runs of each class -> frames for host_rearm.c,
plus the Python action log for comparison. Run from c/variants inside WSL."""
import json, sys, numpy as np
import os
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../.."))
sys.path.insert(0, ROOT); os.chdir(ROOT)
import closed_loop_multi as cl, fdir as fd
R = json.load(open("results.json")); thr = R["thresholds"]; m = R["model"]
qm = dict(Wq=np.array(m["Wq"]), bq=np.array(m["bq"]), mu=np.array(m["mu"]), sd=np.array(m["sd"]), in_scale=16.0)
test = cl.regenerate_test(); out = {}
for f in fd.CLASSES:
    p, Tp = test[f]; k = 4
    ps = {kk: v[:k] for kk, v in p.items()}
    y, narc, truth, safe_t, n_act, log = cl.run_policy(f, ps, Tp[:k], thr, qm, "repeat", 0.0)
    for i in range(k):
        fr = np.concatenate([y[i], Tp[i:i + 1], narc[i:i + 1].astype(float)], 0).T.astype(np.float32)
        fr.tofile(f"c/variants/cl_{f}_{i}.bin")
        out[f"{f}_{i}"] = [[str(a), int(t)] for a, t, c in log[i]]
json.dump(out, open("c/variants/cl_python_log.json", "w"), indent=1)
print(json.dumps(out))
