import sys, os, numpy as np
ROOT = os.path.abspath("../.."); sys.path.insert(0, ROOT); os.chdir(ROOT)
import json, fdir as fd, run_experiments as rx, thruster_sim as ts
thr = json.load(open("results.json"))["thresholds"]
fr = np.fromfile("c/variants/cl_ARC_3.bin", np.float32).reshape(-1, 7)
narc = fr[:, 6].astype(int)[None]
ac = fd.poisson_cusum(narc)
print("py arc first crossing", fd.first_crossing(ac, thr["ARC"]))
print("recycles total", narc.sum(), "first 20 recycle frames after 4000:", np.where(narc[0, 4000:] > 0)[0][:20] + 4000)
print("max narc per frame", narc.max())
