/* Host closed-loop check: telemetry with repeated actions (from closed_loop_multi.py)
 * -> fdir_step + fdir_rearm, with the per-class limits of fdir_cmd.c.
 * frames file: N x (6 float + 1 float narc). Prints "frame action" per action, or "SAFE". */
#include <stdio.h>
#include "fdir.h"
int main(int argc, char **argv)
{
    FILE *fi = fopen(argc > 1 ? argv[1] : "frames.bin", "rb");
    if (!fi) return 1;
    static fdir_t f; fdir_init(&f);
    float v[7]; long k = 0; int n_act[6] = {0}, safe = 0;
    while (!safe && fread(v, sizeof(float), 7, fi) == 7) {
        fdir_frame_t fr = { v[0], v[1], v[2], v[3], v[4], v[5], (uint8_t)v[6] };
        fdir_action_t a = fdir_step(&f, &fr, -200.0f);
        if (a) {
            if (n_act[a] >= 3 || (a == ACT_SWITCH_CATHODE && n_act[a] >= 1)) { printf("SAFE %ld\n", k); safe = 1; }
            else { n_act[a]++; printf("%d %ld\n", (int)a, k); fdir_rearm(&f); }
        }
        k++;
    }
    return 0;
}
