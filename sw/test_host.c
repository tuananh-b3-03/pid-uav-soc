/* test_host.c — chạy C reference trên host với toàn bộ test vector, so bit-exact.
 *
 *   make host_test        (hoặc)
 *   gcc -O2 -Wall -Wextra -fsanitize=undefined -fno-sanitize-recover=all \
 *       -o test_host test_host.c pid_sw.c && ./test_host ../tb/vectors
 *
 * Thoát với mã 0 khi 0 mismatch. In tối đa 20 mismatch đầu tiên.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pid_sw.h"

#define CFG_W 10
#define IN_W  2
#define EXP_W 5

static int read_word(FILE *f, uint32_t *w)
{
    char line[64];
    while (fgets(line, sizeof line, f)) {
        char *p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '\0' || *p == '\n' || *p == '/' || *p == '#') continue;
        *w = (uint32_t)strtoul(p, NULL, 16);
        return 1;
    }
    return 0;
}

static int read_n(FILE *f, uint32_t *w, int n)
{
    for (int k = 0; k < n; k++)
        if (!read_word(f, &w[k])) return 0;
    return 1;
}

static FILE *open_vec(const char *dir, const char *name)
{
    char path[1024];
    snprintf(path, sizeof path, "%s/%s", dir, name);
    FILE *f = fopen(path, "r");
    if (!f) { perror(path); exit(2); }
    return f;
}

int main(int argc, char **argv)
{
    const char *dir = argc > 1 ? argv[1] : "../tb/vectors";
    FILE *fc = open_vec(dir, "vec_cfg.hex");
    FILE *fi = open_vec(dir, "vec_in.hex");
    FILE *fe = open_vec(dir, "vec_exp.hex");
    static const char *name[EXP_W] = {"OUT", "I_STATE", "D_STATE", "P_DBG", "FLAGS"};

    pid_sw_t c;
    memset(&c, 0, sizeof c);
    pid_sw_init(&c);

    uint32_t cw[CFG_W], iw[IN_W], ew[EXP_W];
    long n = 0, errs = 0;
    while (read_n(fc, cw, CFG_W)) {
        if (!read_n(fi, iw, IN_W) || !read_n(fe, ew, EXP_W)) {
            fprintf(stderr, "vector files have different lengths at step %ld\n", n);
            return 2;
        }
        uint32_t ctrl = cw[0];
        c.aw_en   = (ctrl >> 1) & 1u;
        c.d_src   = (ctrl >> 2) & 1u;
        c.kp      = (q16_t)cw[1];
        c.ki_ts   = (q16_t)cw[2];
        c.kd_a    = (q16_t)cw[3];
        c.kd_b    = (q16_t)cw[4];
        c.out_max = (q16_t)cw[5];
        c.out_min = (q16_t)cw[6];
        c.i_max   = (q16_t)cw[7];
        c.i_min   = (q16_t)cw[8];
        if (ctrl & 1u) pid_sw_soft_reset(&c);
        if (ctrl & 8u) c.i_state = (q16_t)cw[9];

        q16_t u = pid_sw_step(&c, (q16_t)iw[0], (q16_t)iw[1]);
        uint32_t got[EXP_W] = {(uint32_t)u, (uint32_t)c.i_state, (uint32_t)c.d_state,
                               (uint32_t)c.p_dbg, c.flags};
        for (int k = 0; k < EXP_W; k++) {
            if (got[k] != ew[k]) {
                if (errs < 20)
                    printf("MISMATCH step %ld %-7s got %08x exp %08x (r=%08x y=%08x)\n",
                           n, name[k], got[k], ew[k], iw[0], iw[1]);
                errs++;
            }
        }
        n++;
    }
    printf("TEST_HOST: %ld vectors, %ld errors\n", n, errs);
    return errs ? 1 : 0;
}
