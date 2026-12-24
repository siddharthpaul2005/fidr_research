#!/usr/bin/env bash
# Builds host_rearm and compares its action times with the Python closed loop.
set -e
cd "$(dirname "$0")"
~/fdir-venv/bin/python make_frames_closedloop.py > /dev/null
gcc -O2 -I.. -o host_rearm ../host_rearm.c ../fdir.c -lm
gcc -O2 -I.. -o host_e2e_new ../host_e2e.c ../fdir.c -lm
for f in cl_*.bin; do echo "${f%.bin}: $(./host_rearm $f | tr '\n' ' ')"; done
