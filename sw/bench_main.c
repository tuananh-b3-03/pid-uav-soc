/* bench_main.c — đo SW baseline của PID trên lõi RV32I (Tuần 3, action item 6).
 *
 * 8 phép đo, mỗi phép đo chạy BV_N = 64 bước của trace vòng kín (sw/bench_vectors.h,
 * sinh từ Golden Model), báo min / mean / max số chu kỳ đã trừ overhead đọc bộ đếm:
 *   1 MUL_I64  một phép nhân Q16.16 qua int64 (libgcc __muldi3)
 *   2 MUL_SA   một phép nhân Q16.16 shift-add viết tay
 *   3 PID1_I64 pid_sw_step,  1 kênh (roll)      4 PID3_I64 pid_sw_step3, 3 kênh
 *   5 PID1_SA  như 3, nhân shift-add             6 PID3_SA  như 4, nhân shift-add
 *   7 PID1_F32 float soft-float, 1 kênh          8 PID3_F32 float soft-float, 3 kênh
 * Các biến thể Q16.16 tự kiểm tra u với Golden (bv_u) -> cột "err" phải bằng 0.
 *
 * Kết quả: (a) mảng bench_res[] trong DMEM, (b) CSV qua UART (115200 baud, mặc định của SoC);
 * tb_soc.v với +firmware in từng byte ra transcript. Build -DNO_F32 để bỏ biến thể
 * soft-float nếu firmware vượt IMEM 16 KB.
 */
#include <stdint.h>
#ifdef HOST
#include "host_soc.h"      /* rdtsc + putchar, chỉ để kiểm logic trên máy tính */
#else
#include "soc.h"           /* UART, cycles() = CYC_LO của cyc_cnt.v */
#endif
#include "q16.h"
#include "pid_sw.h"
#include "pid_float.h"
#include "bench_vectors.h"

/* biến thể shift-add (pid_sw_sa.c) */
q16_t pid_sa_step(pid_sw_t *c, q16_t r, q16_t y);
void  pid_sa_step3(pid_sw_t c[3], const q16_t r[3], const q16_t y[3], q16_t u[3]);
void  pid_sa_init(pid_sw_t *c);

enum { B_MUL_I64 = 1, B_MUL_SA, B_PID1_I64, B_PID3_I64, B_PID1_SA, B_PID3_SA,
       B_PID1_F32, B_PID3_F32, B_COUNT };

typedef struct {
    uint32_t min, max, sum, n, err;
} bench_res_t;

volatile bench_res_t bench_res[B_COUNT];   /* TB có thể dump vùng này từ DMEM */
volatile uint32_t    bench_overhead[2];    /* [0] cặp đọc bộ đếm, [1] khung đo phép nhân */

static volatile int32_t vin_a, vin_b, vout;
static volatile float   vout_f;

static const char *const bench_name[B_COUNT] = {
    "", "MUL_I64", "MUL_SA", "PID1_I64", "PID3_I64", "PID1_SA", "PID3_SA",
    "PID1_F32", "PID3_F32"};

/* ------------------------------------------------------------------ UART */
#ifndef NO_UART
static void uart_putu(uint32_t v)
{
    char buf[11];
    int k = 0;
    do { buf[k++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (k) uart_putc(buf[--k]);
}
#endif

/* ------------------------------------------------------------------ đo */
static void res_init(int b)
{
    bench_res[b].min = 0xFFFFFFFFu;
    bench_res[b].max = 0;
    bench_res[b].sum = 0;
    bench_res[b].n = 0;
    bench_res[b].err = 0;
}

static void res_add(int b, uint32_t dt, uint32_t ovh)
{
    uint32_t c = (dt > ovh) ? dt - ovh : 0;
    if (c < bench_res[b].min) bench_res[b].min = c;
    if (c > bench_res[b].max) bench_res[b].max = c;
    bench_res[b].sum += c;
    bench_res[b].n++;
}

static uint32_t calib_pair(void)
{
    uint32_t best = 0xFFFFFFFFu;
    for (int k = 0; k < 16; k++) {
        uint32_t t0 = cycles();
        uint32_t t1 = cycles();
        if (t1 - t0 < best) best = t1 - t0;
    }
    return best;
}

static uint32_t calib_mul_frame(void)
{
    /* cùng khung với phép đo phép nhân, chỉ bỏ phép nhân */
    uint32_t best = 0xFFFFFFFFu;
    for (int k = 0; k < 16; k++) {
        vin_a = k; vin_b = k;
        uint32_t t0 = cycles();
        int32_t a = vin_a, b = vin_b;
        vout = a ^ b;
        uint32_t t1 = cycles();
        if (t1 - t0 < best) best = t1 - t0;
    }
    return best;
}

static void load_cfg(pid_sw_t *c, int ch)
{
    c->kp = bv_cfg[ch][0]; c->ki_ts = bv_cfg[ch][1];
    c->kd_a = bv_cfg[ch][2]; c->kd_b = bv_cfg[ch][3];
    c->out_max = bv_cfg[ch][4]; c->out_min = bv_cfg[ch][5];
    c->i_max = bv_cfg[ch][6]; c->i_min = bv_cfg[ch][7];
    c->aw_en = 1;
    c->d_src = 1;
}

static void bench_mul(int b, uint32_t ovh)
{
    res_init(b);
    for (int k = 0; k < BV_N; k++) {
        uint8_t o = 0;
        vin_a = bv_cfg[0][0];                     /* Kp roll */
        vin_b = q_sub(bv_r[k][0], bv_y[k][0], &o);  /* e = r - y */
        uint32_t t0 = cycles();
        int32_t a = vin_a, bb = vin_b;
        int32_t r;
        if (b == B_MUL_I64) {
            int64_t p = (int64_t)a * (int64_t)bb + ((int64_t)1 << 15);
            r = (int32_t)(p >> 16);
        } else {
            int64_t p = mul32x32_shiftadd(a, bb) + ((int64_t)1 << 15);
            r = (int32_t)(p >> 16);
        }
        vout = r;
        uint32_t t1 = cycles();
        res_add(b, t1 - t0, ovh);
    }
}

typedef q16_t (*step1_fn)(pid_sw_t *, q16_t, q16_t);
typedef void  (*step3_fn)(pid_sw_t *, const q16_t *, const q16_t *, q16_t *);

static void bench_pid1(int b, step1_fn f, void (*init)(pid_sw_t *), uint32_t ovh)
{
    pid_sw_t c;
    init(&c);
    load_cfg(&c, 0);
    res_init(b);
    for (int k = 0; k < BV_N; k++) {
        q16_t r = bv_r[k][0], y = bv_y[k][0];
        uint32_t t0 = cycles();
        q16_t u = f(&c, r, y);
        uint32_t t1 = cycles();
        vout = u;
        res_add(b, t1 - t0, ovh);
        if (u != bv_u[k][0]) bench_res[b].err++;
    }
}

static void bench_pid3(int b, step3_fn f, void (*init)(pid_sw_t *), uint32_t ovh)
{
    pid_sw_t c[3];
    q16_t u[3];
    for (int ch = 0; ch < 3; ch++) { init(&c[ch]); load_cfg(&c[ch], ch); }
    res_init(b);
    for (int k = 0; k < BV_N; k++) {
        uint32_t t0 = cycles();
        f(c, bv_r[k], bv_y[k], u);
        uint32_t t1 = cycles();
        res_add(b, t1 - t0, ovh);
        for (int ch = 0; ch < 3; ch++)
            if (u[ch] != bv_u[k][ch]) bench_res[b].err++;
    }
}

#ifndef NO_F32
static float q16_to_f(q16_t x) { return (float)x * (1.0f / 65536.0f); }
static float q31_to_f(q16_t x) { return (float)x * (1.0f / 2147483648.0f); }

static void pidf_from_cfg(pidf_t *c, int ch)
{
    pidf_init(c, q16_to_f(bv_cfg[ch][0]), q31_to_f(bv_cfg[ch][1]),
              q31_to_f(bv_cfg[ch][2]), q16_to_f(bv_cfg[ch][3]),
              q16_to_f(bv_cfg[ch][4]), q16_to_f(bv_cfg[ch][6]));
}

static float fr[BV_N][3], fy[BV_N][3];   /* input đã đổi sang float, ngoài vùng đo */

static void bench_f32(uint32_t ovh)
{
    for (int k = 0; k < BV_N; k++)
        for (int ch = 0; ch < 3; ch++) {
            fr[k][ch] = q16_to_f(bv_r[k][ch]);
            fy[k][ch] = q16_to_f(bv_y[k][ch]);
        }
    pidf_t c1, c3[3];
    float u3[3];
    pidf_from_cfg(&c1, 0);
    for (int ch = 0; ch < 3; ch++) pidf_from_cfg(&c3[ch], ch);

    res_init(B_PID1_F32);
    for (int k = 0; k < BV_N; k++) {
        uint32_t t0 = cycles();
        float u = pidf_step(&c1, fr[k][0], fy[k][0]);
        uint32_t t1 = cycles();
        vout_f = u;
        res_add(B_PID1_F32, t1 - t0, ovh);
    }

    res_init(B_PID3_F32);
    for (int k = 0; k < BV_N; k++) {
        uint32_t t0 = cycles();
        pidf_step3(c3, fr[k], fy[k], u3);
        uint32_t t1 = cycles();
        vout_f = u3[0];
        res_add(B_PID3_F32, t1 - t0, ovh);
    }
}

#endif /* NO_F32 */

int main(void)
{
    uint32_t ovh_pair = calib_pair();
    uint32_t ovh_mul  = calib_mul_frame();
    bench_overhead[0] = ovh_pair;
    bench_overhead[1] = ovh_mul;

    bench_mul(B_MUL_I64, ovh_mul);
    bench_mul(B_MUL_SA, ovh_mul);
    bench_pid1(B_PID1_I64, pid_sw_step, pid_sw_init, ovh_pair);
    bench_pid3(B_PID3_I64, pid_sw_step3, pid_sw_init, ovh_pair);
    bench_pid1(B_PID1_SA, pid_sa_step, pid_sa_init, ovh_pair);
    bench_pid3(B_PID3_SA, pid_sa_step3, pid_sa_init, ovh_pair);
#ifndef NO_F32
    bench_f32(ovh_pair);
#endif

#ifndef NO_UART
    uart_puts("bench,min,mean,max,n,err\r\n");
    for (int b = 1; b < B_COUNT; b++) {
        uart_puts(bench_name[b]); uart_putc(',');
        uart_putu(bench_res[b].min); uart_putc(',');
        uart_putu(bench_res[b].sum / bench_res[b].n); uart_putc(',');
        uart_putu(bench_res[b].max); uart_putc(',');
        uart_putu(bench_res[b].n); uart_putc(',');
        uart_putu(bench_res[b].err); uart_puts("\r\n");
    }
    uart_puts("overhead_pair,"); uart_putu(ovh_pair);
    uart_puts("\r\noverhead_mul_frame,"); uart_putu(ovh_mul); uart_puts("\r\nEND\r\n");
#endif
#ifndef HOST
    for (;;) { }                              /* tb_soc.v dừng theo +cycles=N */
#endif
    return 0;
}
