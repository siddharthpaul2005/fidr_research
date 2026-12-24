# A3 – Reduced CUSUM + Kalman variant (no BOCPD) vs full pipeline

Build switch: `-DFDIR_NO_BOCPD` in `fdir.c` / `fdir.h` (default build unchanged).
Vote in the reduced variant: CUSUM AND Kalman must both have latched (or the arc test).
Both builds include the re-arm function `fdir_rearm()` added in the revision.
Scripts (run inside WSL): `build_variants.sh` (sizes, `build_sizes.txt`), `emu_variants.sh`
(Unicorn instruction counts, `emu_counts_*.json`, `emu_breakdown_*.json`), `host_check.sh`
(`host_check.txt`), `host_rearm_check.sh` (`host_rearm_check.txt`).

Toolchain: arm-none-eabi-gcc 14.2.1, newlib 4.6.0 (2026-01 build),
`-mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -Os`,
link `--specs=nano.specs --specs=nosys.specs -nostartfiles -T m4.ld -lm`.
The original paper numbers came from an older newlib build and from `fdir.c` without re-arm,
so they differ slightly (3,442 B, 41,565 instructions). The table below is the revised set.

| Item | Full (2-of-3 incl. BOCPD) | Reduced (CUSUM AND Kalman) |
|---|---|---|
| `fdir.o` text (code + tables) | 3,712 B | 2,224 B |
| `fdir_cmd.o` text (command encoder) | 332 B | 332 B |
| Bare-metal image text + data (incl. libm) | 6,692 + 92 B | 4,580 + 92 B |
| FDIR state RAM (`.bss` minus 36 B harness) | 3,072 B | 512 B |
| Static stack `fdir_detect_z` / `fdir_step` | 352 / 176 B | 48 / 176 B |
| Peak stack in emulation | 552 B | 232 B |
| Instructions/frame, calibration (frames 0–4) | 21,440 – 22,750 | 984 – 989 |
| Instructions/frame, steady state (median, range) | 41,273 (41,221 – 41,343) | 917 (896 – 930) |
| Instructions, isolation + action frame | 42,945 | 2,562 |
| Share in `expf` + helpers (steady frame) | 69 % | 10 % (nominal model only) |
| Est. time at 80 MHz, 1–1.5 cycles/instr | 0.52 – 0.81 ms | 11 – 48 µs |

Host checks:
- `host_check.txt`: the full build reproduces `logs/06_onboard_c_run.txt` exactly; the reduced build gives
  identical CUSUM, Kalman, arc and fused-alarm times, isolation time and action in all 6 demo runs.
- Detection statistics of the reduced vote on the 600-run test set = "Vote without BOCPD" row of Table 3.
