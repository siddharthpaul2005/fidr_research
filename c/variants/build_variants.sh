#!/usr/bin/env bash
# Builds the full FDIR and the reduced CUSUM+Kalman variant (no BOCPD) for Cortex-M4F
# and prints sizes and static stack usage. Run from c/variants/ inside WSL.
set -e
ARM="-mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -Os"
LINK="--specs=nano.specs --specs=nosys.specs"
cd "$(dirname "$0")"
for v in full nobocpd; do
  D=""; [ "$v" = nobocpd ] && D="-DFDIR_NO_BOCPD"
  mkdir -p $v
  arm-none-eabi-gcc $ARM $D -I.. -fstack-usage -c ../fdir.c -o $v/fdir.o
  arm-none-eabi-gcc $ARM $D -I.. -c ../bench.c -o $v/bench.o
  arm-none-eabi-gcc $ARM $LINK -nostartfiles -T ../m4.ld $v/bench.o $v/fdir.o -lm -o $v/bench.elf
  echo "== $v"
  arm-none-eabi-size $v/fdir.o $v/bench.elf
  cat $v/fdir.su
  arm-none-eabi-gcc $ARM -fstack-usage -c ../fdir_cmd.c -o $v/fdir_cmd.o && arm-none-eabi-size $v/fdir_cmd.o && cat $v/fdir_cmd.su
done
