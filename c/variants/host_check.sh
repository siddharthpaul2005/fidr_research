#!/usr/bin/env bash
# Host check: full vs no-BOCPD C build on the same 6 demo runs (seed 1).
set -e
cd "$(dirname "$0")/.."
gcc -O2 -o variants/host_e2e_full host_e2e.c fdir.c -lm
gcc -O2 -DFDIR_NO_BOCPD -o variants/host_e2e_nobocpd host_e2e.c fdir.c -lm
for f in NOM GRID CATH ARC FEED RF; do
  ~/fdir-venv/bin/python make_frames.py $f > /dev/null
  echo "$f full:    $(variants/host_e2e_full)"
  echo "$f nobocpd: $(variants/host_e2e_nobocpd)"
done
