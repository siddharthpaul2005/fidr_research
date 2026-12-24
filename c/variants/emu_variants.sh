#!/usr/bin/env bash
# Instruction counts (Unicorn) for both builds. Run inside WSL with the venv python.
set -e
cd "$(dirname "$0")/.."
PY=~/fdir-venv/bin/python
for v in full nobocpd; do
  $PY emu_count.py variants/$v/bench.elf _$v > variants/emu_count_$v.txt
  $PY emu_breakdown.py variants/$v/bench.elf _$v > variants/emu_breakdown_$v.txt
  mv emu_counts_$v.json emu_breakdown_$v.json variants/
done
echo done
