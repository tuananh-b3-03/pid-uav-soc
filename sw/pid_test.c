/*==============================================================================
 * File        : pid_test.c
 * Project     : PID-UAV-SoC
 * Description : vplan F7 (Tuần 8): firmware chạy PID Engine thật qua bus.
 *
 *   64 bước vòng kín 3 trục của sw/bench_vectors.h (cùng vector với SW baseline
 *   Tuần 3, sinh từ Golden Model), tự kiểm u với bv_u, đo chu kỳ end-to-end:
 *     HW3       1 vòng 3 kênh: ghi 6 input -> START -> chờ DONE -> đọc 3 OUT
 *     HW1       1 vòng 1 kênh (roll)
 *     HW3_WR    tách HW3: ghi input + START
 *     HW3_WAIT            chờ DONE (poll STATUS)
 *     HW3_RD              đọc 3 OUT
 *   Cách đo giống bench_main.c: cycles() trước/sau, trừ overhead một cặp đọc bộ đếm.
 *   Mọi lượt bắt đầu bằng SOFT_RST (FIRST ở bước 0 như Golden).
 *
 *   UART (115200): "NAME,min,mean,max,n,err" như bench_main.c, rồi các dòng
 *   status_err, cycle_last_3ch, cycle_last_1ch, overhead_pair và "PIDTEST PASS|FAIL".
 *   Parse: python model/parse_hw_log.py tb/transcript
 *============================================================================*/
#include <stdint.h>
#include "soc.h"
#include "pid_hw.h"
#include "bench_vectors.h"

enum { R_HW3, R_HW1, R_WR, R_WAIT, R_RD, R_COUNT };
static const char *const res_name[R_COUNT] = {"HW3", "HW1", "HW3_WR", "HW3_WAIT", "HW3_RD"};

typedef struct { uint32_t min, max, sum, n, err; } res_t;
static volatile res_t res[R_COUNT];

static uint32_t status_err;      /* START_ERR / WERR / quá hạn chờ DONE */
static uint32_t cyc3_bad, cyc1_bad;
static uint32_t cyc3_last, cyc1_last;
static volatile int32_t vout;

static void uart_putu(uint32_t v)
{
    char buf[11];
    int k = 0;
    do { buf[k++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (k) uart_putc(buf[--k]);
}

static void res_init(int b)
{
    res[b].min = 0xFFFFFFFFu; res[b].max = 0; res[b].sum = 0; res[b].n = 0; res[b].err = 0;
}

static void res_add(int b, uint32_t dt, uint32_t ovh)
{
    uint32_t c = (dt > ovh) ? dt - ovh : 0;
    if (c < res[b].min) res[b].min = c;
    if (c > res[b].max) res[b].max = c;
    res[b].sum += c;
    res[b].n++;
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

static void check_status(uint32_t st)
{
    if (st == 0u || (st & (PID_STATUS_START_ERR | PID_STATUS_WERR))) {
        status_err++;
        PID_STATUS = PID_STATUS_START_ERR | PID_STATUS_WERR;   /* W1C */
    }
}

/* HW3: một vòng 3 kênh, đo trọn */
static void run_hw3(uint32_t ovh)
{
    int32_t u[3];
    pid_hw_soft_reset(7u);
    res_init(R_HW3);
    const int32_t *pr = bv_r[0], *py = bv_y[0], *pu = bv_u[0];   /* con trỏ: không nhân k*12 trong vùng đo */
    for (int k = 0; k < BV_N; k++, pr += 3, py += 3, pu += 3) {
        uint32_t t0 = cycles();
        uint32_t st = pid_hw_step3(pr, py, u);
        uint32_t t1 = cycles();
        res_add(R_HW3, t1 - t0, ovh);
        check_status(st);
        for (int ch = 0; ch < 3; ch++)
            if (u[ch] != pu[ch]) res[R_HW3].err++;
        cyc3_last = PID_CYCLE_LAST;
        if (cyc3_last != 3u * PID_CYC_PER_CH) cyc3_bad++;
    }
}

/* HW1: kênh roll */
static void run_hw1(uint32_t ovh)
{
    int32_t u;
    pid_hw_soft_reset(1u);
    res_init(R_HW1);
    const int32_t *pr = bv_r[0], *py = bv_y[0], *pu = bv_u[0];
    for (int k = 0; k < BV_N; k++, pr += 3, py += 3, pu += 3) {
        int32_t r = pr[0], y = py[0];
        uint32_t t0 = cycles();
        uint32_t st = pid_hw_step1(0u, r, y, &u);
        uint32_t t1 = cycles();
        res_add(R_HW1, t1 - t0, ovh);
        check_status(st);
        if (u != pu[0]) res[R_HW1].err++;
        cyc1_last = PID_CYCLE_LAST;
        if (cyc1_last != PID_CYC_PER_CH) cyc1_bad++;
    }
}

/* HW3 tách ba pha (các lần đọc bộ đếm thêm vào nên tổng ba pha > HW3 một chút) */
static void run_breakdown(uint32_t ovh)
{
    int32_t u[3];
    pid_hw_soft_reset(7u);
    res_init(R_WR); res_init(R_WAIT); res_init(R_RD);
    const int32_t *pr = bv_r[0], *py = bv_y[0], *pu = bv_u[0];
    for (int k = 0; k < BV_N; k++, pr += 3, py += 3, pu += 3) {
        uint32_t t0 = cycles();
        PID_SP(0) = pr[0];  PID_MEAS(0) = py[0];
        PID_SP(1) = pr[1];  PID_MEAS(1) = py[1];
        PID_SP(2) = pr[2];  PID_MEAS(2) = py[2];
        PID_CTRL = PID_HW_MODE | PID_HW_EN(7u) | PID_CTRL_START;
        uint32_t t1 = cycles();
        uint32_t st = pid_hw_wait();
        uint32_t t2 = cycles();
        u[0] = PID_OUT(0); u[1] = PID_OUT(1); u[2] = PID_OUT(2);
        uint32_t t3 = cycles();
        res_add(R_WR, t1 - t0, ovh);
        res_add(R_WAIT, t2 - t1, ovh);
        res_add(R_RD, t3 - t2, ovh);
        check_status(st);
        for (int ch = 0; ch < 3; ch++)
            if (u[ch] != pu[ch]) res[R_RD].err++;
    }
}

static void put_kv(const char *k, uint32_t v)
{
    uart_puts(k); uart_putc(','); uart_putu(v); uart_puts("\r\n");
}

int main(void)
{
    uart_puts("\r\nPIDTEST F7\r\n");
    if (!pid_hw_present()) {
        uart_puts("PIDTEST FAIL no PID engine (build with PID_MMIO_PRESENT)\r\n");
        for (;;) { }
    }
    for (uint32_t ch = 0; ch < 3u; ch++)
        pid_hw_config(ch, bv_cfg[ch]);

    uint32_t ovh = calib_pair();
    run_hw3(ovh);
    run_hw1(ovh);
    run_breakdown(ovh);
    vout = (int32_t)res[R_HW3].sum;

    uart_puts("bench,min,mean,max,n,err\r\n");
    uint32_t err = 0;
    for (int b = 0; b < R_COUNT; b++) {
        uart_puts(res_name[b]); uart_putc(',');
        uart_putu(res[b].min); uart_putc(',');
        uart_putu(res[b].sum / res[b].n); uart_putc(',');
        uart_putu(res[b].max); uart_putc(',');
        uart_putu(res[b].n); uart_putc(',');
        uart_putu(res[b].err); uart_puts("\r\n");
        err += res[b].err;
    }
    put_kv("status_err", status_err);
    put_kv("cycle_last_3ch", cyc3_last);
    put_kv("cycle_last_1ch", cyc1_last);
    put_kv("cycle_last_bad", cyc3_bad + cyc1_bad);
    put_kv("overhead_pair", ovh);
    err += status_err + cyc3_bad + cyc1_bad;
    uart_puts(err == 0u ? "PIDTEST PASS\r\n" : "PIDTEST FAIL\r\n");
    uart_puts("END\r\n");
    GPIO_OUT = (err == 0u) ? 0x155u : 0x2AAu;
    for (;;) { }
    return 0;
}
