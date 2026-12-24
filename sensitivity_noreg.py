"""
Offset-only self-calibration variant of sensitivity.py (recreated for the revision).

Identical to sensitivity.py except that the 24 h self-calibration fits only a per-channel
offset (no thermal gain beta), i.e. fd.normalised_residuals is called with Tp=None.
Writes sensitivity_noreg_check.json (kept separate so the original
sensitivity_noreg.json can be compared with it).
"""
import fdir as fd

_orig = fd.normalised_residuals
fd.normalised_residuals = lambda y, g, narc, Tp=None: _orig(y, g, narc, None)

src = open("sensitivity.py", encoding="utf-8").read()
assert src.count('"sensitivity.json"') == 1
src = src.replace('"sensitivity.json"', '"sensitivity_noreg_check.json"')
exec(compile(src, "sensitivity.py (offset-only)", "exec"), {"__name__": "__main__"})
