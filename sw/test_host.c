/* test_host.c — chạy C reference trên host với toàn bộ test vector, so bit-exact.
 *
 *   gcc -O2 -Wall -Wextra -Werror -std=c99 -o build_host/th.exe test_host.c pid_sw.c
 *   build_host/th.exe ../tb/vectors
 *
 * Thoát 0 khi cả hai bộ 0 mismatch. In tối đa 20 mismatch đầu mỗi bộ.
 * Dòng cuối: v1.0: N steps, M mismatch; v1.1: N steps, M mismatch
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pid_sw.h"

#define CFG_W   10
#define IN_W     2
#define EXP_W    5
#define CFGX_W  14
#define EXPX_W   6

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

    /* ---- v1.0 test ---- */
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
                               (uint32_t)c.p_dbg, (uint32_t)c.flags};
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
    fclose(fc); fclose(fi); fclose(fe);

    /* ---- v1.1 test ---- */
    FILE *fcx = open_vec(dir, "vecx_cfg.hex");
    FILE *fix = open_vec(dir, "vecx_in.hex");
    FILE *fex = open_vec(dir, "vecx_exp.hex");
    static const char *namex[EXPX_W] = {"OUT", "I_STATE", "D_STATE", "P_DBG", "FLAGS", "U_PREV"};

    pid_sw_t cx;
    memset(&cx, 0, sizeof cx);
    pid_sw_init(&cx);

    uint32_t cxw[CFGX_W], ixw[IN_W], exw[EXPX_W];
    long nx = 0, errsx = 0;
    while (read_n(fcx, cxw, CFGX_W)) {
        if (!read_n(fix, ixw, IN_W) || !read_n(fex, exw, EXPX_W)) {
            fprintf(stderr, "vecx files have different lengths at step %ld\n", nx);
            return 2;
        }
        uint32_t ctrl = cxw[0];

        /* cấu hình cơ bản (nạp lại mỗi bước) */
        cx.aw_en   = (ctrl >> 1) & 1u;
        cx.d_src   = (ctrl >> 2) & 1u;
        cx.kp      = (q16_t)cxw[1];
        cx.ki_ts   = (q16_t)cxw[2];
        cx.kd_a    = (q16_t)cxw[3];
        cx.kd_b    = (q16_t)cxw[4];
        cx.out_max = (q16_t)cxw[5];
        cx.out_min = (q16_t)cxw[6];
        cx.i_max   = (q16_t)cxw[7];
        cx.i_min   = (q16_t)cxw[8];

        /* cấu hình mở rộng v1.1 (nạp lại mỗi bước) */
        cx.spw_en  = (ctrl >> 4) & 1u;
        cx.ff_en   = (ctrl >> 5) & 1u;
        cx.slew_en = (ctrl >> 6) & 1u;
        cx.beta    = (q16_t)cxw[10];
        cx.slew_r  = (q16_t)cxw[11];
        cx.ff      = (q16_t)cxw[12];

        /* áp cờ theo đúng thứ tự Golden: SOFT_RST trước, rồi preset I / U_PREV */
        if (ctrl & 1u)   pid_sw_soft_reset(&cx);
        if (ctrl & 8u)   cx.i_state = (q16_t)cxw[9];    /* PRESET_I */
        if (ctrl & 128u) cx.u_prev  = (q16_t)cxw[13];   /* PRESET_U */

        q16_t u = pid_sw_step(&cx, (q16_t)ixw[0], (q16_t)ixw[1]);
        uint32_t gotx[EXPX_W] = {(uint32_t)u, (uint32_t)cx.i_state, (uint32_t)cx.d_state,
                                 (uint32_t)cx.p_dbg, (uint32_t)(cx.flags & 0x0Fu),
                                 (uint32_t)cx.u_prev};
        for (int k = 0; k < EXPX_W; k++) {
            if (gotx[k] != exw[k]) {
                if (errsx < 20)
                    printf("MISMATCH step %ld %-7s got %08x exp %08x (r=%08x y=%08x)\n",
                           nx, namex[k], gotx[k], exw[k], ixw[0], ixw[1]);
                errsx++;
            }
        }
        nx++;
    }
    fclose(fcx); fclose(fix); fclose(fex);

    printf("v1.0: %ld steps, %ld mismatch; v1.1: %ld steps, %ld mismatch\n",
           n, errs, nx, errsx);
    return (errs || errsx) ? 1 : 0;
}
